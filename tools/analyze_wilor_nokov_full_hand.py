#!/usr/bin/env python3
"""Evaluate all 21 hand joints and 15 proxy bend angles over a full sequence."""

from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict, deque
from pathlib import Path
from typing import Any

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_wilor_nokov_motion import (
    _draw_hand,
    _draw_trail,
    _project_reference,
    _reported_fusion_views,
)
from analyze_wilor_nokov_sequence_metrics import (
    WINDOW_FRAMES,
    _ate_rows,
    _finite_summary,
    _robust_bias,
    _rpe_rows,
    _summary_by_window,
)
from evaluate_wilor_against_nokov import (
    JOINT_NAMES,
    SIDES,
    _load_fusion_rows,
    _marker_reference_in_raw_imu,
    _select_fusion_hands,
)
from render_nokov_wilor_camera_alignment import read_csv


# Internal angle at the named joint. For bend=180-internal_angle the absolute
# WiLoR-minus-GT error is identical, so the report keeps the intuitive bend label.
ANGLE_TRIPLES = (
    ("thumb_cmc_bend", 1, 0, 2),
    ("thumb_mcp_bend", 2, 1, 3),
    ("thumb_ip_bend", 3, 2, 4),
    ("index_mcp_bend", 5, 0, 6),
    ("index_pip_bend", 6, 5, 7),
    ("index_dip_bend", 7, 6, 8),
    ("middle_mcp_bend", 9, 0, 10),
    ("middle_pip_bend", 10, 9, 11),
    ("middle_dip_bend", 11, 10, 12),
    ("ring_mcp_bend", 13, 0, 14),
    ("ring_pip_bend", 14, 13, 15),
    ("ring_dip_bend", 15, 14, 16),
    ("pinky_mcp_bend", 17, 0, 18),
    ("pinky_pip_bend", 18, 17, 19),
    ("pinky_dip_bend", 19, 18, 20),
)
ANGLE_NAMES = tuple(item[0] for item in ANGLE_TRIPLES)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True, type=Path)
    parser.add_argument("--dataset", required=True, type=Path)
    parser.add_argument("--camera", default="camera2")
    parser.add_argument("--calibration-json", required=True, type=Path)
    parser.add_argument("--fusion", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--minimum-common-joints", type=int, default=12)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--max-fusion-hand-radius-m", type=float, default=0.35)
    parser.add_argument("--trail-length", type=int, default=45)
    parser.add_argument("--panel-width", type=int, default=800)
    return parser.parse_args()


def _write_csv(path: Path, rows: list[dict[str, Any]], fields: list[str]) -> None:
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _internal_angle(points: np.ndarray, joint: int, parent: int, child: int) -> float:
    first = points[parent] - points[joint]
    second = points[child] - points[joint]
    denominator = float(np.linalg.norm(first) * np.linalg.norm(second))
    if denominator <= 1e-12:
        return float("nan")
    cosine = np.clip(float(np.dot(first, second) / denominator), -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


def _angle_rows(
    samples: list[dict[str, Any]], windows: tuple[int, ...] = WINDOW_FRAMES,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], float]:
    signed = np.asarray(
        [float(row["prediction_deg"]) - float(row["gt_deg"]) for row in samples],
        dtype=np.float64,
    )
    bias = float(np.median(signed)) if len(signed) else float("nan")
    ate = [{
        "sync_index": int(row["sync_index"]),
        "timestamp_ns": int(row["timestamp_ns"]),
        "side": row["side"],
        "angle_name": row["angle_name"],
        "nokov_deg": float(row["gt_deg"]),
        "wilor_deg": float(row["prediction_deg"]),
        "signed_error_deg": float(error),
        "absolute_error_deg": abs(float(error)),
        "median_bias_deg": bias,
        "bias_aligned_absolute_error_deg": abs(float(error) - bias),
    } for row, error in zip(samples, signed, strict=True)]

    by_sync = {int(row["sync_index"]): row for row in samples}
    rpe: list[dict[str, Any]] = []
    for window in windows:
        for sync_index in sorted(by_sync):
            previous = by_sync.get(sync_index - window)
            if previous is None:
                continue
            current = by_sync[sync_index]
            gt_delta = float(current["gt_deg"]) - float(previous["gt_deg"])
            prediction_delta = (
                float(current["prediction_deg"]) - float(previous["prediction_deg"])
            )
            error = prediction_delta - gt_delta
            rpe.append({
                "sync_index": sync_index,
                "timestamp_ns": int(current["timestamp_ns"]),
                "side": current["side"],
                "angle_name": current["angle_name"],
                "window_frames": window,
                "nokov_delta_deg": gt_delta,
                "wilor_delta_deg": prediction_delta,
                "signed_error_deg": error,
                "rpe_deg": abs(error),
            })
    return ate, rpe, bias


def _angle_window_summary(rows: list[dict[str, Any]]) -> dict[str, Any]:
    return {
        str(window): _finite_summary(
            [float(row["rpe_deg"]) for row in rows if int(row["window_frames"]) == window],
            "deg",
        )
        for window in WINDOW_FRAMES
    }


def _plot_heatmap(
    path: Path, row_names: tuple[str, ...], matrices: dict[str, np.ndarray],
    columns: list[str], unit: str, title: str,
) -> None:
    valid_values = np.concatenate([
        matrix[np.isfinite(matrix)] for matrix in matrices.values()
        if np.any(np.isfinite(matrix))
    ])
    vmax = float(np.percentile(valid_values, 95)) if len(valid_values) else 1.0
    figure, axes = plt.subplots(
        1, 2, figsize=(19, max(7, 0.36 * len(row_names))), sharey=True,
        constrained_layout=True,
    )
    image = None
    for axis, side in zip(axes, SIDES, strict=True):
        matrix = matrices[side]
        image = axis.imshow(matrix, cmap="YlOrRd", vmin=0.0, vmax=vmax, aspect="auto")
        axis.set_xticks(np.arange(len(columns)), columns, rotation=25, ha="right")
        axis.set_yticks(np.arange(len(row_names)), row_names)
        axis.set_title(side.title())
        for row_index in range(matrix.shape[0]):
            for column_index in range(matrix.shape[1]):
                value = matrix[row_index, column_index]
                axis.text(
                    column_index, row_index,
                    "—" if not np.isfinite(value) else f"{value:.1f}",
                    ha="center", va="center", fontsize=7,
                )
    if image is not None:
        figure.colorbar(image, ax=axes, label=unit, fraction=0.025, pad=0.035)
    figure.suptitle(title)
    figure.savefig(path, dpi=180)
    plt.close(figure)


def _median(rows: list[dict[str, Any]], key: str) -> float:
    values = np.asarray([float(row[key]) for row in rows], dtype=np.float64)
    values = values[np.isfinite(values)]
    return float(np.median(values)) if len(values) else float("nan")


def _plot_camera_trajectories(
    path: Path,
    background: np.ndarray,
    trajectory_rows: list[dict[str, Any]],
) -> None:
    rgb = cv2.cvtColor(background, cv2.COLOR_BGR2RGB)
    figure, axes = plt.subplots(2, 2, figsize=(16, 12), sharex=True, sharey=True)
    systems = (("truth", "NOKOV ground truth"), ("wilor", "WiLoR"))
    colors = {"left": "#00d9ff", "right": "#ffd000"}
    for column, (system, title) in enumerate(systems):
        for row_index, point_kind in enumerate(("joints", "center")):
            axis = axes[row_index, column]
            axis.imshow(rgb)
            for side in SIDES:
                if point_kind == "joints":
                    for joint_index in range(21):
                        selected = [
                            row for row in trajectory_rows
                            if row["system"] == system and row["side"] == side
                            and row["point_kind"] == "joint"
                            and int(row["joint_index"]) == joint_index
                        ]
                        axis.plot(
                            [float(row["x_px"]) for row in selected],
                            [float(row["y_px"]) for row in selected],
                            color=colors[side], alpha=0.22, linewidth=0.75,
                        )
                else:
                    selected = [
                        row for row in trajectory_rows
                        if row["system"] == system and row["side"] == side
                        and row["point_kind"] == "center"
                    ]
                    axis.plot(
                        [float(row["x_px"]) for row in selected],
                        [float(row["y_px"]) for row in selected],
                        color=colors[side], alpha=0.92, linewidth=3.0,
                    )
            axis.set_xlim(0, background.shape[1])
            axis.set_ylim(background.shape[0], 0)
            label = "all 21 joint paths" if point_kind == "joints" else "whole-hand centroid path"
            axis.set_title(f"{title}: {label}")
            axis.set_xlabel("camera2 x (px)")
            axis.set_ylabel("camera2 y (px)")
    figure.suptitle(
        "Synchronized camera-plane trajectories (left=cyan, right=yellow)"
    )
    figure.tight_layout()
    figure.savefig(path, dpi=150)
    plt.close(figure)


def _render_camera_trajectory_video(
    path: Path,
    video_path: Path,
    frame_rows: list[dict[str, str]],
    reference_pixels: np.ndarray,
    reference_valid: np.ndarray,
    fusion_rows: dict[int, dict[str, Any]],
    camera_id: str,
    trail_length: int,
    panel_width: int,
) -> None:
    capture = cv2.VideoCapture(str(video_path))
    fps = float(capture.get(cv2.CAP_PROP_FPS) or 30.0)
    source_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    source_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    panel_height = int(round(source_height * panel_width / source_width))
    writer = cv2.VideoWriter(
        str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps,
        (panel_width * 2, panel_height),
    )
    if not writer.isOpened():
        capture.release()
        raise RuntimeError(f"cannot open video writer: {path}")

    colors = ((255, 220, 0), (0, 208, 255))  # BGR: left cyan, right yellow
    trails: dict[tuple[str, int, int], deque[np.ndarray]] = defaultdict(
        lambda: deque(maxlen=trail_length)
    )
    for frame, row in enumerate(frame_rows):
        ok, image = capture.read()
        if not ok:
            break
        sync_index = int(row["sync_index"])
        views = _reported_fusion_views(fusion_rows.get(sync_index, {}), camera_id)
        truth_panel = image.copy()
        wilor_panel = image.copy()
        for side in range(2):
            truth_points = reference_pixels[frame, side]
            truth_valid = reference_valid[frame, side]
            wilor_points = views.get(side)
            wilor_valid = (
                np.isfinite(wilor_points).all(axis=1)
                if wilor_points is not None else np.zeros(21, dtype=bool)
            )
            for system, points, valid in (
                ("truth", truth_points, truth_valid),
                ("wilor", wilor_points, wilor_valid),
            ):
                for joint in range(21):
                    if points is not None and valid[joint]:
                        value = points[joint]
                    else:
                        value = np.full(2, np.nan)
                    trails[(system, side, joint)].append(
                        np.asarray(value, dtype=np.float64)
                    )
            for joint in range(21):
                _draw_trail(
                    truth_panel, trails[("truth", side, joint)], colors[side], 1
                )
                _draw_trail(
                    wilor_panel, trails[("wilor", side, joint)], colors[side], 1
                )
            _draw_hand(truth_panel, truth_points, truth_valid, colors[side])
            if wilor_points is not None:
                _draw_hand(wilor_panel, wilor_points, wilor_valid, colors[side])

        for panel, title in (
            (truth_panel, "NOKOV ground truth: all 21 joints"),
            (wilor_panel, "WiLoR: all 21 joints"),
        ):
            cv2.rectangle(panel, (0, 0), (source_width, 82), (12, 14, 20), -1)
            cv2.putText(
                panel, title, (22, 34), cv2.FONT_HERSHEY_SIMPLEX,
                0.82, (245, 245, 245), 2, cv2.LINE_AA,
            )
            cv2.putText(
                panel,
                f"sync={sync_index}  trail={trail_length} frames  left=cyan right=yellow",
                (22, 68), cv2.FONT_HERSHEY_SIMPLEX,
                0.58, (225, 225, 225), 2, cv2.LINE_AA,
            )
        combined = np.hstack((truth_panel, wilor_panel))
        combined = cv2.resize(
            combined, (panel_width * 2, panel_height), interpolation=cv2.INTER_AREA
        )
        writer.write(combined)
    capture.release()
    writer.release()


def _report_markdown(report: dict[str, Any]) -> str:
    metrics = report["metrics"]
    lines = [
        "# WiLoR—NOKOV 全手21点与关节角度真值分析",
        "",
        "## 总体结果",
        "",
        "| 指标 | 中位数 | P95 |",
        "|---|---:|---:|",
        f"| 全21点局部偏差消除ATE | {metrics['joints']['local_bias_aligned_ate_all']['median_mm']:.2f} mm | {metrics['joints']['local_bias_aligned_ate_all']['p95_mm']:.2f} mm |",
        f"| 15角原始绝对误差 | {metrics['angles']['raw_absolute_error_all']['median_deg']:.2f} deg | {metrics['angles']['raw_absolute_error_all']['p95_deg']:.2f} deg |",
        f"| 15角偏差消除误差 | {metrics['angles']['bias_aligned_absolute_error_all']['median_deg']:.2f} deg | {metrics['angles']['bias_aligned_absolute_error_all']['p95_deg']:.2f} deg |",
        "",
        "### 左右手汇总",
        "",
        "| 侧别 | 21点局部ATE中位数 | 21点局部ATE P95 | 角度原始误差中位数 | 角度偏差消除中位数 |",
        "|---|---:|---:|---:|---:|",
    ]
    for side in SIDES:
        joint = metrics["joints"]["local_bias_aligned_ate_by_side"][side]
        angle_raw = metrics["angles"]["raw_absolute_error_by_side"][side]
        angle_aligned = metrics["angles"]["bias_aligned_absolute_error_by_side"][side]
        lines.append(
            f"| {side} | {joint['median_mm']:.2f} mm | {joint['p95_mm']:.2f} mm "
            f"| {angle_raw['median_deg']:.2f} deg | {angle_aligned['median_deg']:.2f} deg |"
        )
    lines += [
        "",
        "## 全21点局部位置误差（中位数，mm）",
        "",
        "局部坐标以各系统当帧整手共同有效点的质心为原点；ATE对每个关节移除一次全序列XYZ中位固定偏差。",
        "",
        "| 侧别 | 关节 | ATE | 33 ms RPE | 100 ms RPE | 500 ms RPE | 1 s RPE |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for side in SIDES:
        for joint in JOINT_NAMES:
            item = metrics["joints"]["per_side_and_joint"][side][joint]
            rpe = item["local_rpe_by_window_frames"]
            lines.append(
                f"| {side} | {joint} | {item['local_bias_aligned_ate']['median_mm']:.2f} "
                f"| {rpe['1']['median_mm']:.2f} | {rpe['3']['median_mm']:.2f} "
                f"| {rpe['15']['median_mm']:.2f} | {rpe['30']['median_mm']:.2f} |"
            )
    lines += [
        "",
        "## 手指关节角度误差（中位数，deg）",
        "",
        "角度由连续三个NOKOV表面Marker/WiLoR关节点形成的内部夹角计算，因此NOKOV角度是关节角代理真值。",
        "",
        "| 侧别 | 角度 | 原始绝对误差 | 偏差消除误差 | 33 ms RPE | 100 ms RPE | 500 ms RPE | 1 s RPE |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for side in SIDES:
        for name in ANGLE_NAMES:
            item = metrics["angles"]["per_side_and_angle"][side][name]
            rpe = item["rpe_by_window_frames"]
            lines.append(
                f"| {side} | {name} | {item['raw_absolute_error']['median_deg']:.2f} "
                f"| {item['bias_aligned_absolute_error']['median_deg']:.2f} "
                f"| {rpe['1']['median_deg']:.2f} | {rpe['3']['median_deg']:.2f} "
                f"| {rpe['15']['median_deg']:.2f} | {rpe['30']['median_deg']:.2f} |"
            )
    lines += [
        "",
        "## 解释边界",
        "",
        "- NOKOV Marker位于手套表面，不是解剖学关节中心；腕部Marker偏上会影响wrist及以腕部为父点的MCP/CMC角度。",
        "- 每关节全序列偏差消除ATE衡量动态一致性，会移除固定Marker安装偏差，不等同于未经配准的绝对关节位置精度。",
        "- 关节角偏差消除指标会移除每个角度的一项固定中位偏差；原始角度误差同时报告，不能只引用较小的偏差消除结果。",
        "- P95明显高于中位数时通常对应遮挡、错误深度或融合异常；正式结论应同时报告中位数、P95和有效样本数。",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    args = parse_args()
    session = args.session_dir.resolve()
    dataset = args.dataset.resolve()
    fusion_path = args.fusion.resolve()
    calibration_path = args.calibration_json.resolve()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)

    camera = json.loads(
        (dataset / "calibration" / f"{args.camera}.json").read_text(encoding="utf-8")
    )
    calibration = json.loads(calibration_path.read_text(encoding="utf-8"))
    frame_rows = read_csv(dataset / "multiview_frames.csv")
    timestamps = np.asarray(
        [int(row[f"{args.camera}_timestamp_ns"]) for row in frame_rows], dtype=np.int64
    )
    sync_indices = [int(row["sync_index"]) for row in frame_rows]
    mapping = calibration["time"]["base_mapping"]
    target_s = (
        float(mapping["a"])
        * (timestamps - int(mapping["ego_origin_timestamp_ns"])) * 1e-9
        + float(mapping["b_s"])
        + float(calibration["time"].get("selected_correction_s", 0.0))
    )
    reference, reference_valid = _marker_reference_in_raw_imu(
        session, target_s, calibration, args.max_interpolation_gap_s
    )
    reference_pixels, reference_pixel_valid = _project_reference(
        reference, reference_valid, camera
    )
    fusion_rows = _load_fusion_rows(fusion_path)

    joint_samples: dict[tuple[int, int], list[dict[str, Any]]] = {
        (side, joint): [] for side in range(2) for joint in range(21)
    }
    angle_samples: dict[tuple[int, str], list[dict[str, Any]]] = {
        (side, name): [] for side in range(2) for name in ANGLE_NAMES
    }
    camera_trajectory_rows: list[dict[str, Any]] = []
    valid_hand_observations = 0
    for frame, sync_index in enumerate(sync_indices):
        fusion_row = fusion_rows.get(sync_index, {})
        fused = _select_fusion_hands(
            fusion_row, camera,
            reference_pixels[frame], reference_pixel_valid[frame],
            identity_mode="reported", max_hand_radius_m=args.max_fusion_hand_radius_m,
        )
        fused_2d = _reported_fusion_views(fusion_row, args.camera)
        for side in range(2):
            prediction = fused.get(side)
            side_name = SIDES[side]
            for system, points, valid in (
                (
                    "truth", reference_pixels[frame, side],
                    reference_pixel_valid[frame, side],
                ),
                (
                    "wilor", fused_2d.get(side),
                    np.isfinite(fused_2d[side]).all(axis=1)
                    if side in fused_2d else None,
                ),
            ):
                if points is None or valid is None:
                    continue
                finite = valid & np.isfinite(points).all(axis=1)
                for joint in np.flatnonzero(finite):
                    camera_trajectory_rows.append({
                        "sync_index": sync_index,
                        "timestamp_ns": int(timestamps[frame]),
                        "system": system,
                        "side": side_name,
                        "point_kind": "joint",
                        "joint_index": int(joint),
                        "joint_name": JOINT_NAMES[int(joint)],
                        "x_px": float(points[joint, 0]),
                        "y_px": float(points[joint, 1]),
                    })
                if np.any(finite):
                    center = np.mean(points[finite], axis=0)
                    camera_trajectory_rows.append({
                        "sync_index": sync_index,
                        "timestamp_ns": int(timestamps[frame]),
                        "system": system,
                        "side": side_name,
                        "point_kind": "center",
                        "joint_index": -1,
                        "joint_name": "center",
                        "x_px": float(center[0]),
                        "y_px": float(center[1]),
                    })
            if prediction is None:
                continue
            use = (
                reference_valid[frame, side]
                & np.isfinite(reference[frame, side]).all(axis=1)
                & np.isfinite(prediction).all(axis=1)
            )
            if int(np.count_nonzero(use)) < args.minimum_common_joints:
                continue
            valid_hand_observations += 1
            gt_center = np.mean(reference[frame, side, use], axis=0)
            prediction_center = np.mean(prediction[use], axis=0)
            common = {
                "sync_index": sync_index,
                "timestamp_ns": int(timestamps[frame]),
                "side": SIDES[side],
            }
            for joint in np.flatnonzero(use):
                joint_samples[(side, int(joint))].append({
                    **common,
                    "gt": reference[frame, side, joint],
                    "prediction": prediction[joint],
                    "gt_local": reference[frame, side, joint] - gt_center,
                    "prediction_local": prediction[joint] - prediction_center,
                })
            for angle_name, joint, parent, child in ANGLE_TRIPLES:
                indices = np.asarray([parent, joint, child])
                if not use[indices].all():
                    continue
                gt_angle = _internal_angle(reference[frame, side], joint, parent, child)
                prediction_angle = _internal_angle(prediction, joint, parent, child)
                if np.isfinite(gt_angle) and np.isfinite(prediction_angle):
                    angle_samples[(side, angle_name)].append({
                        **common,
                        "angle_name": angle_name,
                        "gt_deg": gt_angle,
                        "prediction_deg": prediction_angle,
                    })

    joint_global_ate: list[dict[str, Any]] = []
    joint_local_ate: list[dict[str, Any]] = []
    joint_global_rpe: list[dict[str, Any]] = []
    joint_local_rpe: list[dict[str, Any]] = []
    joint_biases: dict[str, dict[str, Any]] = {side: {} for side in SIDES}
    per_joint: dict[str, dict[str, Any]] = {side: {} for side in SIDES}
    for side in range(2):
        for joint, joint_name in enumerate(JOINT_NAMES):
            samples = joint_samples[(side, joint)]
            global_bias = _robust_bias(samples, "gt", "prediction")
            local_bias = _robust_bias(samples, "gt_local", "prediction_local")
            global_ate = _ate_rows(samples, "gt", "prediction", global_bias)
            local_ate = _ate_rows(samples, "gt_local", "prediction_local", local_bias)
            global_rpe = _rpe_rows(samples, "gt", "prediction")
            local_rpe = _rpe_rows(samples, "gt_local", "prediction_local")
            for rows in (global_ate, local_ate, global_rpe, local_rpe):
                for row in rows:
                    row.update({"joint_index": joint, "joint_name": joint_name})
            joint_global_ate.extend(global_ate)
            joint_local_ate.extend(local_ate)
            joint_global_rpe.extend(global_rpe)
            joint_local_rpe.extend(local_rpe)
            joint_biases[SIDES[side]][joint_name] = {
                "global_xyz_mm": (global_bias * 1000.0).tolist(),
                "local_xyz_mm": (local_bias * 1000.0).tolist(),
            }
            per_joint[SIDES[side]][joint_name] = {
                "sample_count": len(samples),
                "global_bias_aligned_ate": _finite_summary(
                    [float(row["ate_mm"]) for row in global_ate], "mm"
                ),
                "local_bias_aligned_ate": _finite_summary(
                    [float(row["ate_mm"]) for row in local_ate], "mm"
                ),
                "global_rpe_by_window_frames": _summary_by_window(global_rpe),
                "local_rpe_by_window_frames": _summary_by_window(local_rpe),
            }

    angle_ate: list[dict[str, Any]] = []
    angle_rpe: list[dict[str, Any]] = []
    angle_biases: dict[str, dict[str, float]] = {side: {} for side in SIDES}
    per_angle: dict[str, dict[str, Any]] = {side: {} for side in SIDES}
    for side in range(2):
        for angle_name in ANGLE_NAMES:
            ate, rpe, bias = _angle_rows(angle_samples[(side, angle_name)])
            angle_ate.extend(ate)
            angle_rpe.extend(rpe)
            angle_biases[SIDES[side]][angle_name] = bias
            per_angle[SIDES[side]][angle_name] = {
                "sample_count": len(ate),
                "median_bias_deg": bias,
                "raw_absolute_error": _finite_summary(
                    [float(row["absolute_error_deg"]) for row in ate], "deg"
                ),
                "bias_aligned_absolute_error": _finite_summary(
                    [float(row["bias_aligned_absolute_error_deg"]) for row in ate], "deg"
                ),
                "rpe_by_window_frames": _angle_window_summary(rpe),
            }

    ate_fields = [
        "sync_index", "timestamp_ns", "side", "joint_index", "joint_name",
        "bias_x_mm", "bias_y_mm", "bias_z_mm",
        "error_x_mm", "error_y_mm", "error_z_mm", "ate_mm",
    ]
    rpe_fields = [
        "sync_index", "timestamp_ns", "side", "joint_index", "joint_name",
        "window_frames", "error_x_mm", "error_y_mm", "error_z_mm", "rpe_mm",
    ]
    _write_csv(output / "joint_global_ate.csv", joint_global_ate, ate_fields)
    _write_csv(output / "joint_local_ate.csv", joint_local_ate, ate_fields)
    _write_csv(output / "joint_global_rpe.csv", joint_global_rpe, rpe_fields)
    _write_csv(output / "joint_local_rpe.csv", joint_local_rpe, rpe_fields)
    _write_csv(output / "joint_angle_errors.csv", angle_ate, [
        "sync_index", "timestamp_ns", "side", "angle_name", "nokov_deg", "wilor_deg",
        "signed_error_deg", "absolute_error_deg", "median_bias_deg",
        "bias_aligned_absolute_error_deg",
    ])
    _write_csv(output / "joint_angle_rpe.csv", angle_rpe, [
        "sync_index", "timestamp_ns", "side", "angle_name", "window_frames",
        "nokov_delta_deg", "wilor_delta_deg", "signed_error_deg", "rpe_deg",
    ])
    _write_csv(output / "camera2_all_21_joint_trajectories.csv", camera_trajectory_rows, [
        "sync_index", "timestamp_ns", "system", "side", "point_kind",
        "joint_index", "joint_name", "x_px", "y_px",
    ])

    manifest = json.loads((dataset / "manifest.json").read_text(encoding="utf-8"))
    video_path = (
        dataset / "cameras" / camera["camera_id"]
        / manifest["storage"]["video_filename"]
    )
    capture = cv2.VideoCapture(str(video_path))
    capture.set(cv2.CAP_PROP_POS_FRAMES, len(frame_rows) // 2)
    ok, background = capture.read()
    capture.release()
    if not ok:
        width, height = camera["image_size"]
        background = np.zeros((height, width, 3), dtype=np.uint8)
    _plot_camera_trajectories(
        output / "camera2_all_21_joint_trajectory_overview.png",
        background,
        camera_trajectory_rows,
    )
    _render_camera_trajectory_video(
        output / "camera2_all_21_joint_trajectory_comparison.mp4",
        video_path,
        frame_rows,
        reference_pixels,
        reference_pixel_valid,
        fusion_rows,
        args.camera,
        args.trail_length,
        args.panel_width,
    )

    joint_matrices: dict[str, np.ndarray] = {}
    for side in SIDES:
        matrix = np.full((21, 5), np.nan)
        for index, joint_name in enumerate(JOINT_NAMES):
            item = per_joint[side][joint_name]
            matrix[index, 0] = item["local_bias_aligned_ate"]["median_mm"]
            for column, window in enumerate(WINDOW_FRAMES, start=1):
                matrix[index, column] = item["local_rpe_by_window_frames"][str(window)]["median_mm"]
        joint_matrices[side] = matrix
    _plot_heatmap(
        output / "joint_position_error_heatmap.png", JOINT_NAMES, joint_matrices,
        ["local ATE", "33ms", "100ms", "500ms", "1s"], "median error (mm)",
        "All 21 joints: local bias-aligned ATE and local motion RPE",
    )

    angle_matrices: dict[str, np.ndarray] = {}
    for side in SIDES:
        matrix = np.full((len(ANGLE_NAMES), 6), np.nan)
        for index, angle_name in enumerate(ANGLE_NAMES):
            item = per_angle[side][angle_name]
            matrix[index, 0] = item["raw_absolute_error"]["median_deg"]
            matrix[index, 1] = item["bias_aligned_absolute_error"]["median_deg"]
            for column, window in enumerate(WINDOW_FRAMES, start=2):
                matrix[index, column] = item["rpe_by_window_frames"][str(window)]["median_deg"]
        angle_matrices[side] = matrix
    _plot_heatmap(
        output / "joint_angle_error_heatmap.png", ANGLE_NAMES, angle_matrices,
        ["raw", "bias aligned", "33ms", "100ms", "500ms", "1s"],
        "median error (deg)", "15 proxy finger bend angles: absolute error and motion RPE",
    )

    fusion_summary_path = fusion_path.parent / "summary.json"
    fusion_summary = (
        json.loads(fusion_summary_path.read_text(encoding="utf-8"))
        if fusion_summary_path.exists() else {}
    )
    accepted_rate = float(fusion_summary.get("accepted_rate", 0.0))
    mismatch = int(fusion_summary.get("association_handedness_violation_count", 0))
    report = {
        "schema": "wilor_nokov_full_hand_joint_angle_metrics_v1",
        "status": "ok" if accepted_rate >= 0.5 and mismatch == 0 else "needs_review",
        "method": {
            "joint_ate": "Per side/joint, subtract one full-sequence coordinate-wise median WiLoR-minus-NOKOV bias, then evaluate residual position.",
            "joint_rpe": "Compare full XYZ joint displacement vectors over 1/3/15/30-frame sliding windows after removing each system's instantaneous hand centroid.",
            "angle": "Internal angle of three consecutive proxy joints; report raw absolute error, per-track median-bias-aligned error, and angle-change RPE.",
            "window_frames": list(WINDOW_FRAMES),
            "window_seconds_at_30fps": [window / 30.0 for window in WINDOW_FRAMES],
        },
        "inputs": {
            "session": str(session),
            "dataset": str(dataset),
            "camera": args.camera,
            "calibration_json": str(calibration_path),
            "calibration_status": calibration.get("status"),
            "fusion": str(fusion_path),
            "frame_count": len(frame_rows),
            "valid_hand_observations": valid_hand_observations,
            "fusion_accepted_rate": accepted_rate,
            "fusion_identity_violations": mismatch,
            "minimum_common_joints": args.minimum_common_joints,
        },
        "metrics": {
            "joints": {
                "global_bias_aligned_ate_all": _finite_summary(
                    [float(row["ate_mm"]) for row in joint_global_ate], "mm"
                ),
                "local_bias_aligned_ate_all": _finite_summary(
                    [float(row["ate_mm"]) for row in joint_local_ate], "mm"
                ),
                "global_rpe_all_by_window_frames": _summary_by_window(joint_global_rpe),
                "local_rpe_all_by_window_frames": _summary_by_window(joint_local_rpe),
                "local_bias_aligned_ate_by_side": {
                    side: _finite_summary([
                        float(row["ate_mm"]) for row in joint_local_ate
                        if row["side"] == side
                    ], "mm")
                    for side in SIDES
                },
                "local_rpe_by_side_and_window_frames": {
                    side: _summary_by_window([
                        row for row in joint_local_rpe if row["side"] == side
                    ])
                    for side in SIDES
                },
                "bias_xyz_mm": joint_biases,
                "per_side_and_joint": per_joint,
            },
            "angles": {
                "raw_absolute_error_all": _finite_summary(
                    [float(row["absolute_error_deg"]) for row in angle_ate], "deg"
                ),
                "bias_aligned_absolute_error_all": _finite_summary(
                    [float(row["bias_aligned_absolute_error_deg"]) for row in angle_ate], "deg"
                ),
                "rpe_all_by_window_frames": _angle_window_summary(angle_rpe),
                "raw_absolute_error_by_side": {
                    side: _finite_summary([
                        float(row["absolute_error_deg"]) for row in angle_ate
                        if row["side"] == side
                    ], "deg")
                    for side in SIDES
                },
                "bias_aligned_absolute_error_by_side": {
                    side: _finite_summary([
                        float(row["bias_aligned_absolute_error_deg"])
                        for row in angle_ate if row["side"] == side
                    ], "deg")
                    for side in SIDES
                },
                "rpe_by_side_and_window_frames": {
                    side: _angle_window_summary([
                        row for row in angle_rpe if row["side"] == side
                    ])
                    for side in SIDES
                },
                "median_bias_deg": angle_biases,
                "per_side_and_angle": per_angle,
            },
        },
        "files": {
            "report_zh": "full_21_joint_angle_report_zh.md",
            "joint_position_heatmap": "joint_position_error_heatmap.png",
            "joint_angle_heatmap": "joint_angle_error_heatmap.png",
            "joint_global_ate_csv": "joint_global_ate.csv",
            "joint_local_ate_csv": "joint_local_ate.csv",
            "joint_global_rpe_csv": "joint_global_rpe.csv",
            "joint_local_rpe_csv": "joint_local_rpe.csv",
            "joint_angle_errors_csv": "joint_angle_errors.csv",
            "joint_angle_rpe_csv": "joint_angle_rpe.csv",
            "camera2_all_21_joint_trajectory_plot": "camera2_all_21_joint_trajectory_overview.png",
            "camera2_all_21_joint_trajectory_csv": "camera2_all_21_joint_trajectories.csv",
            "camera2_all_21_joint_trajectory_video": "camera2_all_21_joint_trajectory_comparison.mp4",
        },
        "limitations": [
            "NOKOV glove-surface markers are physical proxies, not anatomical joint centers.",
            "The high wrist marker biases wrist position and wrist-parent CMC/MCP angle proxies.",
            "Per-track bias alignment removes constant placement error and must not be described as raw absolute anatomical accuracy.",
        ],
    }
    (output / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    (output / "full_21_joint_angle_report_zh.md").write_text(
        _report_markdown(report), encoding="utf-8"
    )
    print(json.dumps({
        "status": report["status"],
        "inputs": report["inputs"],
        "joint_metrics": {
            key: value for key, value in report["metrics"]["joints"].items()
            if key.endswith("_all") or key.endswith("_window_frames")
        },
        "angle_metrics": {
            key: value for key, value in report["metrics"]["angles"].items()
            if key.endswith("_all") or key.endswith("_window_frames")
        },
        "output": str(output),
    }, ensure_ascii=False, indent=2))
    return 0 if report["status"] == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
