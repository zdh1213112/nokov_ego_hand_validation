#!/usr/bin/env python3
"""Exploratory head-only mount calibration on one session, held-out evaluation on another.

Frame convention: M_i=T_N_B (NOKOV world to head rigid body), E_i=T_P_H
(PICO world to headset), X=T_B_H (headset frame expressed in the rigid-body
frame).  M_i X=Y E_i, where Y is a session-specific world-frame transform.
The head-only hand-eye fit eliminates Y through relative motions.  Evaluation
compares relative poses in the *initial headset local frame* and therefore
does not fit a world transform on the held-out recording.

This remains calibration-dependent: PICO headset poses help estimate X.
Do not describe these results as independent absolute ground truth.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import (
    average_transforms,
    interpolate_pose_series,
    inverse_transform,
    load_nokov_pose_csv,
    load_pico_pose_csv,
    metric_summary,
    pose_errors,
    pose_matrices,
    se3_record,
)
from synchronize_pico_nokov import _robust_affine_clock_fit
from synchronize_pico_nokov_tracker_rotation import correlation, masked_signal


@dataclass
class AlignedHead:
    time_s: np.ndarray
    pico_head: np.ndarray
    nokov_rigid: np.ndarray
    max_bracket_gap_s: np.ndarray


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration-session", type=Path, required=True)
    parser.add_argument("--evaluation-session", type=Path, required=True)
    parser.add_argument("--head-rigid", default="pico_hmd")
    parser.add_argument("--calibration-end-s", type=float, default=16.0)
    parser.add_argument("--pair-stride", type=int, default=25)
    parser.add_argument("--minimum-pair-rotation-deg", type=float, default=3.0)
    parser.add_argument("--maximum-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--endpoint-window-s", type=float, default=0.5)
    parser.add_argument("--output-dir", type=Path)
    return parser.parse_args()


def host_clock_rows(path: Path, *, head_rigid: str | None) -> tuple[np.ndarray, np.ndarray]:
    is_pico = head_rigid is None
    device_key = "head_timestamp_ns" if is_pico else "device_timestamp_raw"
    host_key = "host_receive_perf_ns" if is_pico else "receive_perf_ns"
    scale = 1e-9 if is_pico else 0.001
    with path.open(newline="", encoding="utf-8-sig") as stream:
        rows = [
            row for row in csv.DictReader(stream)
            if row.get("valid_numeric") == "1"
            and (is_pico or row.get("rigid_body_name") == head_rigid)
        ]
    if len(rows) < 30:
        raise ValueError(f"insufficient host-clock rows in {path}")
    device = np.asarray([int(row[device_key]) for row in rows], dtype=np.int64)
    host = np.asarray([int(row[host_key]) for row in rows], dtype=np.int64)
    keep = np.r_[True, np.diff(device) > 0]
    device, host = device[keep], host[keep]
    return (device - device[0]).astype(np.float64) * scale, host


def clock_prior(pico_csv: Path, nokov_csv: Path, head_rigid: str) -> dict[str, Any]:
    p_device, p_host = host_clock_rows(pico_csv, head_rigid=None)
    n_device, n_host = host_clock_rows(nokov_csv, head_rigid=head_rigid)
    origin = min(int(p_host[0]), int(n_host[0]))
    p_s = (p_host - origin).astype(np.float64) * 1e-9
    n_s = (n_host - origin).astype(np.float64) * 1e-9
    p_slope, p_intercept, p_residual, p_keep = _robust_affine_clock_fit(p_device, p_s)
    n_slope, n_intercept, n_residual, n_keep = _robust_affine_clock_fit(n_device, n_s)
    return {
        "a": p_slope / n_slope,
        "host_prior_b_s": (p_intercept - n_intercept) / n_slope,
        "pico_host_residual_p95_ms": float(np.percentile(np.abs(p_residual[p_keep]), 95) * 1000),
        "nokov_host_residual_p95_ms": float(np.percentile(np.abs(n_residual[n_keep]), 95) * 1000),
        "pico_host_rows": int(len(p_device)),
        "nokov_host_rows": int(len(n_device)),
    }


def head_rotation_sync(
    pico: Any, nokov: Any, prior: dict[str, Any], *, block_s: float = 8.0,
) -> dict[str, Any]:
    """Refine only when a head rotation block has a strong, non-boundary peak."""
    pt, pv, pm = masked_signal(pico, int(pico.timestamps[0]), 1e-9, smooth_ms=200)
    nt, nv, nm = masked_signal(nokov, int(nokov.timestamps[0]), 0.001, smooth_ms=200)
    a = float(prior["a"])
    host_b = float(prior["host_prior_b_s"])
    offsets = host_b + np.arange(-100, 101, dtype=np.float64) * 0.001
    candidates = np.asarray([
        np.interp(a * pt + offset, nt, nv, left=np.nan, right=np.nan)
        for offset in offsets
    ])
    common = np.isfinite(pv) & np.all(np.isfinite(candidates), axis=0)
    blocks: list[dict[str, Any]] = []
    selected: list[float] = []
    for index, start in enumerate(np.arange(0.0, pt[-1], block_s)):
        keep = common & (pt >= start + 0.5) & (pt < start + block_s - 0.5)
        rows = int(np.count_nonzero(keep))
        if rows < 150:
            continue
        p_std = float(np.std(pv[keep]))
        n_std = float(np.std(candidates[len(offsets) // 2, keep]))
        scores = np.asarray([correlation(pv[keep], item[keep]) for item in candidates])
        if not np.isfinite(scores).any():
            continue
        peak_index = int(np.nanargmax(scores))
        best_correlation = float(scores[peak_index])
        boundary = peak_index in (0, len(offsets) - 1)
        accepted = (
            p_std >= 0.15 and n_std >= 0.15 and best_correlation >= 0.90
            and not boundary
        )
        offset_s = float(offsets[peak_index])
        if accepted:
            selected.append(offset_s)
        blocks.append({
            "index": index,
            "start_s": float(start),
            "end_s": float(min(start + block_s, pt[-1])),
            "rows": rows,
            "pico_speed_std_rad_s": p_std,
            "nokov_speed_std_rad_s": n_std,
            "best_correlation": best_correlation,
            "best_offset_from_host_ms": (offset_s - host_b) * 1000.0,
            "boundary_peak": boundary,
            "accepted_for_refinement": accepted,
        })
    fitted_b = float(np.median(selected)) if selected else host_b
    return {
        **prior,
        "selected_b_s": fitted_b,
        "selected_b_from_host_ms": (fitted_b - host_b) * 1000.0,
        "selected_block_count": len(selected),
        "strategy": (
            "host_prior_plus_selected_head_rotation_blocks" if selected
            else "host_prior_only_no_qualified_head_rotation_blocks"
        ),
        "blocks": blocks,
        "pico_mask": pm,
        "nokov_mask": nm,
        "quality_status": "needs_review",  # No independent block-level timing validation here.
    }


def load_session(session: Path, rigid: str) -> tuple[Any, Any, dict[str, Any], Path]:
    pico_csv = session / "pico" / "pico_head_poses.csv"
    cleaned = session / "nokov_cleaned" / "nokov_rigid_bodies_cleaned.csv"
    if not cleaned.exists():
        raise FileNotFoundError(
            f"{cleaned} is missing; first run clean_nokov_rigid_body_poses.py "
            f"--session-dir {session} --rigid-body {rigid}"
        )
    pico = load_pico_pose_csv(pico_csv)
    nokov = load_nokov_pose_csv(cleaned, rigid)
    prior = clock_prior(pico_csv, cleaned, rigid)
    sync = head_rotation_sync(pico, nokov, prior)
    return pico, nokov, sync, cleaned


def align(pico: Any, nokov: Any, a: float, b_s: float, max_gap_s: float) -> AlignedHead:
    pt = (pico.timestamps - pico.timestamps[0]).astype(np.float64) * 1e-9
    nt = (nokov.timestamps - nokov.timestamps[0]).astype(np.float64) * 0.001
    interpolated, valid, bracket = interpolate_pose_series(
        nt, nokov, a * pt + b_s, max_gap_s,
    )
    if np.count_nonzero(valid) < 100:
        raise RuntimeError(f"only {int(np.count_nonzero(valid))} synchronized head poses")
    return AlignedHead(
        pt[valid], pose_matrices(pico.subset(valid)),
        pose_matrices(interpolated.subset(valid)), bracket[valid],
    )


def mount_motion_pairs(
    aligned: AlignedHead, start_s: float, end_s: float,
    stride: int, minimum_rotation_deg: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    time, pico, nokov = aligned.time_s, aligned.pico_head, aligned.nokov_rigid
    a_rotvec: list[np.ndarray] = []
    b_rotvec: list[np.ndarray] = []
    a_rotation: list[np.ndarray] = []
    a_translation: list[np.ndarray] = []
    b_translation: list[np.ndarray] = []
    for lag_s in (0.5, 1.0, 2.0, 4.0):
        for first in range(0, len(time), stride):
            second = int(np.searchsorted(time, time[first] + lag_s))
            if second >= len(time) or time[first] < start_s or time[second] > end_s:
                continue
            a = inverse_transform(nokov[first]) @ nokov[second]
            b = inverse_transform(pico[first]) @ pico[second]
            vector_a = Rotation.from_matrix(a[:3, :3]).as_rotvec()
            if np.linalg.norm(vector_a) < np.deg2rad(minimum_rotation_deg):
                continue
            a_rotvec.append(vector_a)
            b_rotvec.append(Rotation.from_matrix(b[:3, :3]).as_rotvec())
            a_rotation.append(a[:3, :3])
            a_translation.append(a[:3, 3])
            b_translation.append(b[:3, 3])
    if len(a_rotvec) < 20:
        raise RuntimeError(
            f"only {len(a_rotvec)} sufficiently rotated head motion pairs in "
            f"{start_s:.1f}–{end_s:.1f} s"
        )
    return tuple(map(np.asarray, (a_rotvec, b_rotvec, a_rotation, a_translation, b_translation)))


def solve_mount(
    aligned: AlignedHead, start_s: float, end_s: float, stride: int,
    minimum_rotation_deg: float,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Solve A X = X B from head motions; X is T_B_H."""
    va, vb, ra, ta, tb = mount_motion_pairs(
        aligned, start_s, end_s, stride, minimum_rotation_deg,
    )
    rotation, _ = Rotation.align_vectors(va, vb)
    for _ in range(3):
        residual = np.linalg.norm(va - rotation.apply(vb), axis=1)
        keep = residual < np.percentile(residual, 80)
        rotation, _ = Rotation.align_vectors(va[keep], vb[keep])
    angular_residual = np.linalg.norm(va - rotation.apply(vb), axis=1)
    lhs = ra - np.eye(3)
    rhs = rotation.apply(tb) - ta
    translation, _, rank, singular_values = np.linalg.lstsq(
        lhs.reshape(-1, 3), rhs.reshape(-1), rcond=None,
    )
    closure_mm = np.linalg.norm(lhs @ translation - rhs, axis=1) * 1000.0
    mount = np.eye(4)
    mount[:3, :3] = rotation.as_matrix()
    mount[:3, 3] = translation
    diagnostics = {
        "time_range_s": [start_s, end_s],
        "pair_count": len(va),
        "translation_linear_rank": int(rank),
        "translation_singular_values": singular_values.tolist(),
        "translation_singular_ratio_min_max": float(singular_values[-1] / singular_values[0]),
        "motion_rotation_axis_singular_values": np.linalg.svd(va, compute_uv=False).tolist(),
        "motion_rotation_residual_deg": metric_summary(np.degrees(angular_residual)),
        "motion_translation_closure_mm": metric_summary(closure_mm),
    }
    return mount, diagnostics


def geometric_median(points: np.ndarray) -> np.ndarray:
    """A rotation-equivariant robust center for a short endpoint window."""
    center = np.mean(points, axis=0)
    for _ in range(100):
        distance = np.linalg.norm(points - center, axis=1)
        if np.any(distance < 1e-12):
            return points[np.argmin(distance)]
        weight = 1.0 / distance
        updated = np.sum(points * weight[:, None], axis=0) / np.sum(weight)
        if np.linalg.norm(updated - center) < 1e-12:
            return updated
        center = updated
    return center


def endpoint_summary(aligned: AlignedHead, mount: np.ndarray, window_s: float) -> dict[str, Any]:
    time = aligned.time_s
    nokov_head = aligned.nokov_rigid @ mount
    pico_head = aligned.pico_head
    first = time < time[0] + window_s
    last = time > time[-1] - window_s
    if np.count_nonzero(first) < 3 or np.count_nonzero(last) < 3:
        raise RuntimeError("fewer than three samples in a head endpoint window")
    def displacement(poses: np.ndarray) -> tuple[np.ndarray, float]:
        before = geometric_median(poses[first, :3, 3])
        after = geometric_median(poses[last, :3, 3])
        delta_mm = (after - before) * 1000.0
        return delta_mm, float(np.linalg.norm(delta_mm))
    nokov_xyz, nokov_norm = displacement(nokov_head)
    pico_xyz, pico_norm = displacement(pico_head)
    _, rigid_origin_norm = displacement(aligned.nokov_rigid)
    def window_spread(poses: np.ndarray, mask: np.ndarray) -> float:
        points = poses[mask, :3, 3]
        center = geometric_median(points)
        return float(np.percentile(np.linalg.norm(points - center, axis=1), 95) * 1000)
    spread = {
        "nokov_head_center_first": window_spread(nokov_head, first),
        "nokov_head_center_last": window_spread(nokov_head, last),
        "pico_head_first": window_spread(pico_head, first),
        "pico_head_last": window_spread(pico_head, last),
    }
    return {
        "window_s": window_s,
        "first_count": int(np.count_nonzero(first)),
        "last_count": int(np.count_nonzero(last)),
        "nokov_head_center_displacement_xyz_nokov_axes_mm": nokov_xyz.tolist(),
        "pico_head_displacement_xyz_pico_axes_mm": pico_xyz.tolist(),
        "nokov_head_center_displacement_magnitude_mm": nokov_norm,
        "nokov_rigid_origin_displacement_magnitude_mm": rigid_origin_norm,
        "pico_head_displacement_magnitude_mm": pico_norm,
        "signed_magnitude_difference_mm": pico_norm - nokov_norm,
        "absolute_magnitude_difference_mm": abs(pico_norm - nokov_norm),
        "endpoint_window_position_spread_p95_mm": spread,
        "endpoint_quality": "moving_window_needs_review" if max(spread.values()) > 2.0 else "stationary_window",
    }


def evaluate(aligned: AlignedHead, mount: np.ndarray, window_s: float) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    time = aligned.time_s
    nokov_head = aligned.nokov_rigid @ mount
    pico_head = aligned.pico_head
    first = time < time[0] + window_s
    nokov_initial = average_transforms(nokov_head[first])
    pico_initial = average_transforms(pico_head[first])
    nokov_increment = inverse_transform(nokov_initial)[None] @ nokov_head
    pico_increment = inverse_transform(pico_initial)[None] @ pico_head
    position_error, rotation_error = pose_errors(nokov_increment, pico_increment)
    position_mm = position_error * 1000.0
    rotation_deg = np.degrees(rotation_error)
    summary: dict[str, Any] = {
        "definition": "relative to each system's initial headset frame after applying fixed T_B_H",
        "aligned_frame_count": len(time),
        "duration_s": float(time[-1] - time[0]),
        "interpolation_gap_p95_ms": float(np.percentile(aligned.max_bracket_gap_s, 95) * 1000),
        "relative_translation_error_mm": metric_summary(position_mm),
        "relative_rotation_error_deg": metric_summary(rotation_deg),
        "endpoint": endpoint_summary(aligned, mount, window_s),
    }
    windows: dict[str, Any] = {}
    for window_s_ in (0.1, 0.5, 1.0):
        ending = np.searchsorted(time, time + window_s_, side="left")
        beginning = np.flatnonzero(ending < len(time))
        ending = ending[beginning]
        relative_n = inverse_transform(nokov_head[beginning]) @ nokov_head[ending]
        relative_p = inverse_transform(pico_head[beginning]) @ pico_head[ending]
        err_pos, err_rot = pose_errors(relative_n, relative_p)
        windows[f"{window_s_:g}s"] = {
            "count": len(beginning),
            "translation_mm": metric_summary(err_pos * 1000.0),
            "rotation_deg": metric_summary(np.degrees(err_rot)),
        }
    summary["relative_pose_error_windows"] = windows
    frame_rows = [
        {
            "pico_relative_s": float(time[index] - time[0]),
            "relative_translation_error_mm": float(position_mm[index]),
            "relative_rotation_error_deg": float(rotation_deg[index]),
            "pico_cumulative_displacement_mm": float(
                np.linalg.norm(pico_increment[index, :3, 3]) * 1000
            ),
            "nokov_corrected_cumulative_displacement_mm": float(
                np.linalg.norm(nokov_increment[index, :3, 3]) * 1000
            ),
        }
        for index in range(len(time))
    ]
    return summary, frame_rows


def write_report(path: Path, report: dict[str, Any]) -> None:
    cal = report["calibration"]
    val = report["evaluation"]
    endpoint = val["endpoint"]
    position = val["relative_translation_error_mm"]
    rotation = val["relative_rotation_error_deg"]
    lines = [
        f"# PICO 头显：{Path(report['calibration_session']).name} 标定、"
        f"{Path(report['evaluation_session']).name} 独立验证（探索性）",
        "",
        f"- 状态：`{report['status']}`；不能作为独立毫米级绝对精度声明。",
        "- 标定数据用头显运动拟合固定 `T_B_H`；验证数据仅使用冻结的外参评价，未重新拟合安装外参。",
        "- 逐帧误差在各自初始头显局部坐标系下比较，不对验证轨迹做整体最优拟合。",
        "- 外参求解使用了被测 PICO 头显数据，属于校准依赖的跨数据集验证。",
        "",
        "| 验证集指标 | 结果 |",
        "|---|---:|",
        f"| NOKOV 刚体原点首末位移模长（未校正，仅供对照） | {endpoint['nokov_rigid_origin_displacement_magnitude_mm']:.3f} mm |",
        f"| NOKOV 换算到头显中心后的首末位移模长 | {endpoint['nokov_head_center_displacement_magnitude_mm']:.3f} mm |",
        f"| PICO 头显首末位移模长 | {endpoint['pico_head_displacement_magnitude_mm']:.3f} mm |",
        f"| 首末位移模长绝对差 | {endpoint['absolute_magnitude_difference_mm']:.3f} mm |",
        f"| 首末窗口质量 | `{endpoint['endpoint_quality']}` |",
        f"| 逐帧初始相对平移误差 median / P95 | {position['median']:.3f} / {position['p95']:.3f} mm |",
        f"| 逐帧初始相对旋转误差 median / P95 | {rotation['median']:.3f} / {rotation['p95']:.3f}° |",
        "",
        f"标定集拟合出的头显→刚体平移为 `{[round(x * 1000, 3) for x in cal['T_B_H']['translation_m']]}` mm。",
        f"用于外参拟合的时间段为 `{cal['fit']['time_range_s']}` s，运动对数为 `{cal['fit']['pair_count']}`。",
        f"首末各 {endpoint['window_s']:.2f} s 窗口的 P95 点位散布见 `summary.json`；窗口未静止会影响端点位移。",
        "",
        "## 质量限制",
        "",
    ]
    for warning in report["warnings"]:
        lines.append(f"- {warning}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    args = parse_args()
    cal_dir = args.calibration_session.resolve()
    eval_dir = args.evaluation_session.resolve()
    if cal_dir == eval_dir:
        raise ValueError("calibration and evaluation sessions must be different")
    if args.calibration_end_s <= 4 or args.pair_stride < 1 or args.endpoint_window_s <= 0:
        raise ValueError("invalid calibration or endpoint parameters")
    out = (args.output_dir or eval_dir / "evaluation" / "pico_head_mount_cross_session").resolve()
    out.mkdir(parents=True, exist_ok=True)

    pico_cal, nokov_cal, sync_cal, nokov_cal_path = load_session(cal_dir, args.head_rigid)
    pico_eval, nokov_eval, sync_eval, nokov_eval_path = load_session(eval_dir, args.head_rigid)
    cal_aligned = align(
        pico_cal, nokov_cal, sync_cal["a"], sync_cal["selected_b_s"],
        args.maximum_interpolation_gap_s,
    )
    train_end = min(args.calibration_end_s, float(cal_aligned.time_s[-1]))
    mount, fit = solve_mount(
        cal_aligned, 0.0, train_end, args.pair_stride, args.minimum_pair_rotation_deg,
    )
    stability: dict[str, Any] | None = None
    try:
        late_mount, late_fit = solve_mount(
            cal_aligned, train_end, float(cal_aligned.time_s[-1]),
            args.pair_stride, args.minimum_pair_rotation_deg,
        )
        stability = {
            "later_segment_fit": late_fit,
            "later_segment_translation_difference_mm": float(
                np.linalg.norm(mount[:3, 3] - late_mount[:3, 3]) * 1000
            ),
            "later_segment_rotation_difference_deg": float(np.degrees(
                Rotation.from_matrix(mount[:3, :3].T @ late_mount[:3, :3]).magnitude()
            )),
        }
    except RuntimeError as exc:
        stability = {"later_segment_error": str(exc)}

    eval_aligned = align(
        pico_eval, nokov_eval, sync_eval["a"], sync_eval["selected_b_s"],
        args.maximum_interpolation_gap_s,
    )
    evaluation, frames = evaluate(eval_aligned, mount, args.endpoint_window_s)
    sensitivity: list[dict[str, Any]] = []
    for shift_ms in (-50.0, -25.0, 0.0, 25.0, 50.0):
        shifted = align(
            pico_eval, nokov_eval, sync_eval["a"],
            sync_eval["selected_b_s"] + shift_ms / 1000.0,
            args.maximum_interpolation_gap_s,
        )
        shifted_eval, _ = evaluate(shifted, mount, args.endpoint_window_s)
        sensitivity.append({
            "shift_from_selected_ms": shift_ms,
            "relative_translation_median_mm": shifted_eval["relative_translation_error_mm"]["median"],
            "relative_translation_p95_mm": shifted_eval["relative_translation_error_mm"]["p95"],
            "endpoint_magnitude_difference_mm": shifted_eval["endpoint"]["absolute_magnitude_difference_mm"],
        })
    evaluation["time_offset_sensitivity"] = sensitivity
    warnings = [
        "验证集头显角速度没有达到可独立验证的时间同步质量门；使用主机时钟先验，时间精度待复核。",
        "标定集后段与前段分别拟合的外参不一致时，需把该差异视为安装外参不确定性。",
        "NOKOV 刚体点阵几何稳定不等于其相对头显外壳绝对固定。",
        "头显安装外参来自被测 PICO 位姿；验证集虽未参与安装外参拟合，但并非外部独立几何测量。",
    ]
    if max(evaluation["endpoint"]["endpoint_window_position_spread_p95_mm"].values()) > 2.0:
        warnings.append("首末端点窗口至少一侧 P95 点位散布超过 2 mm；端点位移差受窗口取样影响。")
    if stability and stability.get("later_segment_translation_difference_mm", 0) > 5.0:
        warnings.append(
            f"标定集前后段外参平移相差 {stability['later_segment_translation_difference_mm']:.2f} mm，"
            "目前不宜宣称毫米级绝对精度。"
        )
    report = {
        "schema": "pico_head_mount_cross_session_v1",
        "status": "exploratory_needs_review",
        "calibration_session": str(cal_dir),
        "evaluation_session": str(eval_dir),
        "head_rigid_body": args.head_rigid,
        "calibration": {
            "nokov_cleaned_csv": str(nokov_cal_path),
            "time_sync": sync_cal,
            "T_B_H": se3_record(mount),
            "fit": fit,
            "time_segment_stability": stability,
        },
        "evaluation": {
            **evaluation,
            "nokov_cleaned_csv": str(nokov_eval_path),
            "time_sync": sync_eval,
        },
        "warnings": warnings,
    }
    (out / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    with (out / "frame_metrics.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(frames[0].keys()))
        writer.writeheader()
        writer.writerows(frames)
    write_report(out / "report.md", report)
    print(json.dumps({
        "output_dir": str(out),
        "status": report["status"],
        "T_B_H_translation_mm": (mount[:3, 3] * 1000).tolist(),
        "calibration_stability": stability,
        "evaluation_endpoint": evaluation["endpoint"],
        "evaluation_relative_translation_error_mm": evaluation["relative_translation_error_mm"],
        "evaluation_relative_rotation_error_deg": evaluation["relative_rotation_error_deg"],
        "evaluation_sync_strategy": sync_eval["strategy"],
    }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
