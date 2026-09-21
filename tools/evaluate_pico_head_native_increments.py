#!/usr/bin/env python3
"""Compare native-frame head motion *magnitudes*, without a mount or world transform.

The two streams are paired in time.  For each stream independently, translation
is measured from its first paired frame and rotation is measured relative to
that frame.  Only scalar translation lengths and rotation angles are compared;
native XYZ vectors and full rotations are not directly comparable.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_pico_head_mount_cross_session import align, geometric_median, load_session
from pico_tracker_validation_core import metric_summary


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--head-rigid", default="pico_hmd")
    parser.add_argument("--endpoint-window-s", type=float, default=0.5)
    parser.add_argument("--maximum-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--output-dir", type=Path)
    return parser.parse_args()


def rotation_from_first(poses: np.ndarray) -> np.ndarray:
    relative = poses[0, :3, :3].T @ poses[:, :3, :3]
    return np.degrees(Rotation.from_matrix(relative).magnitude())


def endpoint(poses: np.ndarray, time: np.ndarray, window_s: float) -> dict[str, float]:
    first = time < time[0] + window_s
    last = time > time[-1] - window_s
    if np.count_nonzero(first) < 3 or np.count_nonzero(last) < 3:
        raise ValueError("endpoint windows need at least three aligned frames")
    start_points = poses[first, :3, 3]
    end_points = poses[last, :3, 3]
    start = geometric_median(start_points)
    end = geometric_median(end_points)
    return {
        "displacement_magnitude_mm": float(np.linalg.norm(end - start) * 1000),
        "first_window_spread_p95_mm": float(
            np.percentile(np.linalg.norm(start_points - start, axis=1), 95) * 1000
        ),
        "last_window_spread_p95_mm": float(
            np.percentile(np.linalg.norm(end_points - end, axis=1), 95) * 1000
        ),
    }


def compare(aligned: object, window_s: float) -> tuple[dict, list[dict]]:
    time = aligned.time_s
    pico = aligned.pico_head
    nokov = aligned.nokov_rigid
    p_length = np.linalg.norm(pico[:, :3, 3] - pico[0, :3, 3], axis=1) * 1000
    n_length = np.linalg.norm(nokov[:, :3, 3] - nokov[0, :3, 3], axis=1) * 1000
    p_angle = rotation_from_first(pico)
    n_angle = rotation_from_first(nokov)
    length_signed = p_length - n_length
    angle_signed = p_angle - n_angle
    p_end = endpoint(pico, time, window_s)
    n_end = endpoint(nokov, time, window_s)
    spread = max(
        p_end["first_window_spread_p95_mm"], p_end["last_window_spread_p95_mm"],
        n_end["first_window_spread_p95_mm"], n_end["last_window_spread_p95_mm"],
    )
    windows = {}
    for lag_s in (0.1, 0.5, 1.0):
        second = np.searchsorted(time, time + lag_s)
        first = np.flatnonzero(second < len(time))
        second = second[first]
        p_step = np.linalg.norm(pico[second, :3, 3] - pico[first, :3, 3], axis=1) * 1000
        n_step = np.linalg.norm(nokov[second, :3, 3] - nokov[first, :3, 3], axis=1) * 1000
        p_rot = np.degrees(Rotation.from_matrix(
            np.swapaxes(pico[first, :3, :3], 1, 2) @ pico[second, :3, :3]
        ).magnitude())
        n_rot = np.degrees(Rotation.from_matrix(
            np.swapaxes(nokov[first, :3, :3], 1, 2) @ nokov[second, :3, :3]
        ).magnitude())
        windows[f"{lag_s:g}s"] = {
            "sample_count": len(first),
            "translation_magnitude_error_mm": metric_summary(np.abs(p_step - n_step)),
            "rotation_angle_magnitude_error_deg": metric_summary(np.abs(p_rot - n_rot)),
        }
    result = {
        "definition": {
            "baseline": "first synchronized sample of each stream, separately",
            "translation_error": "abs(norm(p_P(t)-p_P(0))-norm(p_N(t)-p_N(0)))",
            "rotation_error": "abs(angle(R_P(0)^T R_P(t))-angle(R_N(0)^T R_N(t)))",
            "mount_extrinsic_used": False,
            "world_axis_mapping_used": False,
            "translation_vectors_compared": False,
        },
        "aligned_frame_count": len(time),
        "aligned_pico_time_range_s": [float(time[0]), float(time[-1])],
        "duration_s": float(time[-1] - time[0]),
        "translation_magnitude_error_mm": metric_summary(np.abs(length_signed)),
        "rotation_angle_magnitude_error_deg": metric_summary(np.abs(angle_signed)),
        "endpoint_window_s": window_s,
        "endpoint_window_quality": (
            "moving_window_needs_review" if spread > 2.0 else "stationary_window"
        ),
        "endpoint": {
            "nokov_rigid_origin": n_end,
            "pico_head_origin": p_end,
            "signed_magnitude_difference_mm": (
                p_end["displacement_magnitude_mm"] - n_end["displacement_magnitude_mm"]
            ),
            "absolute_magnitude_difference_mm": abs(
                p_end["displacement_magnitude_mm"] - n_end["displacement_magnitude_mm"]
            ),
        },
        "windowed_rpe": windows,
    }
    rows = [
        {
            "pico_relative_s": float(time[index] - time[0]),
            "pico_translation_from_first_mm": float(p_length[index]),
            "nokov_translation_from_first_mm": float(n_length[index]),
            "translation_signed_magnitude_difference_mm": float(length_signed[index]),
            "translation_absolute_magnitude_error_mm": float(abs(length_signed[index])),
            "pico_rotation_from_first_deg": float(p_angle[index]),
            "nokov_rotation_from_first_deg": float(n_angle[index]),
            "rotation_absolute_angle_error_deg": float(abs(angle_signed[index])),
        }
        for index in range(len(time))
    ]
    return result, rows


def report_text(summary: dict) -> str:
    result = summary["results"]
    end = result["endpoint"]
    translation = result["translation_magnitude_error_mm"]
    rotation = result["rotation_angle_magnitude_error_deg"]
    return "\n".join([
        "# PICO 头显与 NOKOV 头显刚体：各自坐标系的增量模长比较",
        "",
        f"- 数据：`{summary['session']}`；状态：`{summary['status']}`。",
        f"- 同步策略：`{summary['time_sync']['strategy']}`；共同区间：{result['duration_s']:.3f} s。",
        "- 两套轨迹各以自己的首个同步帧为零点；不使用世界轴向映射或头显安装外参。",
        "- 只比较位移模长和旋转角模长，不直接相减不同坐标系的 XYZ 或完整旋转。",
        "",
        "| 指标 | 数值 |",
        "|---|---:|",
        f"| NOKOV 刚体原点首末窗口位移 | {end['nokov_rigid_origin']['displacement_magnitude_mm']:.3f} mm |",
        f"| PICO 头显定位原点首末窗口位移 | {end['pico_head_origin']['displacement_magnitude_mm']:.3f} mm |",
        f"| 首末窗口位移模长绝对差 | {end['absolute_magnitude_difference_mm']:.3f} mm |",
        f"| 相对首帧的逐帧位移模长误差 median / P95 | {translation['median']:.3f} / {translation['p95']:.3f} mm |",
        f"| 相对首帧的逐帧旋转角模长误差 median / P95 | {rotation['median']:.3f} / {rotation['p95']:.3f}° |",
        f"| 首末窗口质量 | `{result['endpoint_window_quality']}` |",
        "",
        "## 解释边界",
        "",
        "旋转角模长不受固定安装朝向影响，但丢失旋转轴向信息。头显混合旋转时，"
        "NOKOV 刚体原点与 PICO 定位原点不是同一个物理点；位移模长差包含旋转杠杆臂，"
        "不能直接称为 PICO 头显定位中心的真值误差。若同步或首末窗口质量未通过，"
        "数值只能用于诊断。",
        "",
    ])


def main() -> None:
    args = arguments()
    if args.endpoint_window_s <= 0 or args.maximum_interpolation_gap_s <= 0:
        raise ValueError("window and interpolation gap must be positive")
    session = args.session_dir.resolve()
    pico, nokov, sync, cleaned = load_session(session, args.head_rigid)
    aligned = align(
        pico, nokov, sync["a"], sync["selected_b_s"],
        args.maximum_interpolation_gap_s,
    )
    result, rows = compare(aligned, args.endpoint_window_s)
    out = (args.output_dir or session / "evaluation" / "pico_head_native_increments").resolve()
    out.mkdir(parents=True, exist_ok=True)
    summary = {
        "schema": "pico_head_native_increments_v1",
        "session": str(session),
        "status": "exploratory_needs_review" if (
            sync["selected_block_count"] == 0 or
            result["endpoint_window_quality"] != "stationary_window"
        ) else "diagnostic",
        "head_rigid_body": args.head_rigid,
        "nokov_cleaned_csv": str(cleaned),
        "time_sync": sync,
        "results": result,
    }
    (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    with (out / "initial_frame_metrics.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    (out / "report.md").write_text(report_text(summary), encoding="utf-8")
    print(json.dumps({"output_dir": str(out), "status": summary["status"], "results": result}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
