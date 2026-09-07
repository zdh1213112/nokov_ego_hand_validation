#!/usr/bin/env python3
"""Analyze synchronized WiLoR fingertip and whole-hand motion against NOKOV."""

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

from diagnose_nokov_coordinate_chain import inverse
from evaluate_wilor_against_nokov import (
    HAND_EDGES,
    JOINT_NAMES,
    SIDES,
    _load_fusion_rows,
    _marker_reference_in_raw_imu,
    _select_fusion_hands,
)
from render_nokov_wilor_camera_alignment import (
    project_double_sphere,
    read_csv,
    transform_points,
)


TIP_INDICES = (4, 8, 12, 16, 20)
TIP_NAMES = ("thumb", "index", "middle", "ring", "pinky")
TIP_LABELS = ("T", "I", "M", "R", "P")
TRUTH_COLORS = ((255, 220, 0), (0, 220, 255))  # BGR: left cyan, right yellow
WILOR_COLORS = ((255, 0, 220), (0, 140, 255))  # BGR: left magenta, right orange


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True, type=Path)
    parser.add_argument("--dataset", required=True, type=Path)
    parser.add_argument("--camera", default="camera2")
    parser.add_argument("--calibration-json", required=True, type=Path)
    parser.add_argument("--fusion", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--max-fusion-hand-radius-m", type=float, default=0.35)
    parser.add_argument("--minimum-common-joints", type=int, default=12)
    parser.add_argument("--trail-length", type=int, default=45)
    parser.add_argument("--panel-width", type=int, default=800)
    return parser.parse_args()


def _finite_summary(values: list[float], unit: str) -> dict[str, Any]:
    data = np.asarray(values, dtype=np.float64)
    data = data[np.isfinite(data)]
    if not len(data):
        return {
            "count": 0,
            f"mean_{unit}": None,
            f"median_{unit}": None,
            f"p95_{unit}": None,
            f"max_{unit}": None,
        }
    return {
        "count": int(len(data)),
        f"mean_{unit}": float(np.mean(data)),
        f"median_{unit}": float(np.median(data)),
        f"p95_{unit}": float(np.percentile(data, 95)),
        f"max_{unit}": float(np.max(data)),
    }


def _write_csv(path: Path, rows: list[dict[str, Any]], fields: list[str]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _project_reference(
    reference_3d: np.ndarray,
    reference_valid: np.ndarray,
    camera: dict[str, Any],
) -> tuple[np.ndarray, np.ndarray]:
    camera_from_base = inverse(np.asarray(camera["T_base_camera"], dtype=np.float64))
    pixels = np.full(reference_3d.shape[:-1] + (2,), np.nan, dtype=np.float64)
    valid_pixels = np.zeros(reference_valid.shape, dtype=bool)
    for frame in range(len(reference_3d)):
        for side in range(2):
            selected = np.flatnonzero(reference_valid[frame, side])
            if not len(selected):
                continue
            camera_points = transform_points(
                camera_from_base, reference_3d[frame, side, selected]
            )
            projected, valid = project_double_sphere(camera, camera_points)
            pixels[frame, side, selected[valid]] = projected[valid]
            valid_pixels[frame, side, selected[valid]] = True
    return pixels, valid_pixels


def _fusion_view_points(hand_row: dict[str, Any], camera_id: str) -> np.ndarray | None:
    view = hand_row.get("views", {}).get(camera_id)
    if not isinstance(view, dict):
        return None
    points = np.asarray(view.get("joints_2d", []), dtype=np.float64)
    return points if points.shape == (21, 2) else None


def _reported_fusion_views(row: dict[str, Any], camera_id: str) -> dict[int, np.ndarray]:
    result: dict[int, np.ndarray] = {}
    for hand in row.get("hands", []):
        side = hand.get("side")
        points = _fusion_view_points(hand, camera_id)
        if side is None or int(side) not in (0, 1) or points is None:
            continue
        result[int(side)] = points
    return result


def _hand_centroid_translation(
    reference: np.ndarray,
    reference_valid: np.ndarray,
    prediction: np.ndarray,
    minimum_common_joints: int,
) -> dict[str, Any] | None:
    use = reference_valid & np.isfinite(reference).all(axis=1) & np.isfinite(prediction).all(axis=1)
    if int(np.count_nonzero(use)) < minimum_common_joints:
        return None
    reference_center = np.mean(reference[use], axis=0)
    prediction_center = np.mean(prediction[use], axis=0)
    delta_mm = (prediction_center - reference_center) * 1000.0
    return {
        "common_joint_count": int(np.count_nonzero(use)),
        "reference_center_m": reference_center,
        "prediction_center_m": prediction_center,
        "delta_mm": delta_mm,
        "error_mm": float(np.linalg.norm(delta_mm)),
    }


def _self_referenced_motion(
    reference: np.ndarray,
    reference_valid: np.ndarray,
    prediction: np.ndarray,
    timestamps: np.ndarray,
    sync_indices: list[int],
    minimum_common_joints: int,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Compare motion after each system is independently zeroed at its first valid pose."""
    center_baselines: dict[int, tuple[int, np.ndarray, np.ndarray]] = {}
    tip_baselines: dict[tuple[int, int], tuple[int, np.ndarray, np.ndarray]] = {}
    local_baselines: dict[tuple[int, int], tuple[np.ndarray, np.ndarray]] = {}
    center_rows: list[dict[str, Any]] = []
    tip_rows: list[dict[str, Any]] = []
    for frame, sync_index in enumerate(sync_indices):
        for side in range(2):
            predicted = prediction[frame, side]
            use = (
                reference_valid[frame, side]
                & np.isfinite(reference[frame, side]).all(axis=1)
                & np.isfinite(predicted).all(axis=1)
            )
            if int(np.count_nonzero(use)) < minimum_common_joints:
                continue
            gt_center = np.mean(reference[frame, side, use], axis=0)
            wilor_center = np.mean(predicted[use], axis=0)
            if side not in center_baselines:
                center_baselines[side] = (sync_index, gt_center.copy(), wilor_center.copy())
            baseline_sync, gt_center_0, wilor_center_0 = center_baselines[side]
            gt_displacement_mm = (gt_center - gt_center_0) * 1000.0
            wilor_displacement_mm = (wilor_center - wilor_center_0) * 1000.0
            center_error_mm = wilor_displacement_mm - gt_displacement_mm
            center_rows.append({
                "sync_index": sync_index,
                "timestamp_ns": int(timestamps[frame]),
                "side": SIDES[side],
                "baseline_sync_index": baseline_sync,
                "common_joint_count": int(np.count_nonzero(use)),
                "gt_dx_mm": float(gt_displacement_mm[0]),
                "gt_dy_mm": float(gt_displacement_mm[1]),
                "gt_dz_mm": float(gt_displacement_mm[2]),
                "gt_displacement_mm": float(np.linalg.norm(gt_displacement_mm)),
                "wilor_dx_mm": float(wilor_displacement_mm[0]),
                "wilor_dy_mm": float(wilor_displacement_mm[1]),
                "wilor_dz_mm": float(wilor_displacement_mm[2]),
                "wilor_displacement_mm": float(np.linalg.norm(wilor_displacement_mm)),
                "error_dx_mm": float(center_error_mm[0]),
                "error_dy_mm": float(center_error_mm[1]),
                "error_dz_mm": float(center_error_mm[2]),
                "translation_motion_error_mm": float(np.linalg.norm(center_error_mm)),
            })
            for joint, tip_name in zip(TIP_INDICES, TIP_NAMES):
                if not use[joint]:
                    continue
                key = (side, joint)
                gt_tip = reference[frame, side, joint]
                wilor_tip = predicted[joint]
                gt_local = gt_tip - gt_center
                wilor_local = wilor_tip - wilor_center
                if key not in tip_baselines:
                    tip_baselines[key] = (
                        sync_index, gt_tip.copy(), wilor_tip.copy()
                    )
                    local_baselines[key] = (gt_local.copy(), wilor_local.copy())
                tip_baseline_sync, gt_tip_0, wilor_tip_0 = tip_baselines[key]
                gt_tip_displacement_mm = (gt_tip - gt_tip_0) * 1000.0
                wilor_tip_displacement_mm = (wilor_tip - wilor_tip_0) * 1000.0
                tip_motion_error_mm = (
                    wilor_tip_displacement_mm - gt_tip_displacement_mm
                )
                gt_local_0, wilor_local_0 = local_baselines[key]
                gt_local_motion_mm = (gt_local - gt_local_0) * 1000.0
                wilor_local_motion_mm = (wilor_local - wilor_local_0) * 1000.0
                local_motion_error_mm = wilor_local_motion_mm - gt_local_motion_mm
                local_pose_error_mm = (wilor_local - gt_local) * 1000.0
                tip_rows.append({
                    "sync_index": sync_index,
                    "timestamp_ns": int(timestamps[frame]),
                    "side": SIDES[side],
                    "joint_index": joint,
                    "fingertip": tip_name,
                    "baseline_sync_index": tip_baseline_sync,
                    "gt_dx_mm": float(gt_tip_displacement_mm[0]),
                    "gt_dy_mm": float(gt_tip_displacement_mm[1]),
                    "gt_dz_mm": float(gt_tip_displacement_mm[2]),
                    "gt_displacement_mm": float(np.linalg.norm(gt_tip_displacement_mm)),
                    "wilor_dx_mm": float(wilor_tip_displacement_mm[0]),
                    "wilor_dy_mm": float(wilor_tip_displacement_mm[1]),
                    "wilor_dz_mm": float(wilor_tip_displacement_mm[2]),
                    "wilor_displacement_mm": float(np.linalg.norm(wilor_tip_displacement_mm)),
                    "error_dx_mm": float(tip_motion_error_mm[0]),
                    "error_dy_mm": float(tip_motion_error_mm[1]),
                    "error_dz_mm": float(tip_motion_error_mm[2]),
                    "fingertip_motion_error_mm": float(np.linalg.norm(tip_motion_error_mm)),
                    "local_pose_error_mm": float(np.linalg.norm(local_pose_error_mm)),
                    "local_articulation_motion_error_mm": float(np.linalg.norm(local_motion_error_mm)),
                })
    return center_rows, tip_rows


def _draw_hand(
    image: np.ndarray,
    points: np.ndarray,
    valid: np.ndarray,
    color: tuple[int, int, int],
) -> None:
    finite = valid & np.isfinite(points).all(axis=1)
    rounded = np.rint(np.nan_to_num(points)).astype(np.int32)
    for start, end in HAND_EDGES:
        if finite[start] and finite[end]:
            cv2.line(image, tuple(rounded[start]), tuple(rounded[end]), color, 3, cv2.LINE_AA)
    for joint in np.flatnonzero(finite):
        center = tuple(rounded[joint])
        cv2.circle(image, center, 5, color, -1, cv2.LINE_AA)
        cv2.circle(image, center, 7, (10, 10, 10), 1, cv2.LINE_AA)


def _draw_trail(
    image: np.ndarray,
    points: deque[np.ndarray],
    color: tuple[int, int, int],
    thickness: int,
) -> None:
    values = list(points)
    denominator = max(len(values) - 1, 1)
    for index in range(1, len(values)):
        start, end = values[index - 1], values[index]
        if not (np.isfinite(start).all() and np.isfinite(end).all()):
            continue
        # Preserve one color per hand while making older history unobtrusive.
        brightness = 0.22 + 0.78 * index / denominator
        faded = tuple(int(round(channel * brightness)) for channel in color)
        cv2.line(
            image, tuple(np.rint(start).astype(int)), tuple(np.rint(end).astype(int)),
            faded, thickness, cv2.LINE_AA,
        )


def _draw_tip_labels(
    image: np.ndarray,
    points: np.ndarray,
    valid: np.ndarray,
    color: tuple[int, int, int],
) -> None:
    for joint, label in zip(TIP_INDICES, TIP_LABELS):
        if valid[joint] and np.isfinite(points[joint]).all():
            x, y = np.rint(points[joint]).astype(int)
            cv2.putText(
                image, label, (x + 7, y - 7), cv2.FONT_HERSHEY_SIMPLEX,
                0.48, color, 2, cv2.LINE_AA,
            )


def _append_trails(
    trails: dict[tuple[str, int, int], deque[np.ndarray]],
    system: str,
    side: int,
    points: np.ndarray | None,
    valid: np.ndarray | None,
) -> None:
    for joint in (*TIP_INDICES, -1):
        if points is None or valid is None:
            value = np.full(2, np.nan)
        elif joint == -1:
            use = valid & np.isfinite(points).all(axis=1)
            value = np.mean(points[use], axis=0) if np.any(use) else np.full(2, np.nan)
        else:
            value = points[joint] if valid[joint] else np.full(2, np.nan)
        trails[(system, side, joint)].append(np.asarray(value, dtype=np.float64))


def _render_video(
    output_path: Path,
    video_path: Path,
    rows: list[dict[str, str]],
    reference_pixels: np.ndarray,
    reference_valid: np.ndarray,
    fusion_rows: dict[int, dict[str, Any]],
    frame_metrics: dict[tuple[int, int], dict[str, float]],
    camera_id: str,
    trail_length: int,
    panel_width: int,
) -> None:
    capture = cv2.VideoCapture(str(video_path))
    fps = float(capture.get(cv2.CAP_PROP_FPS) or 30.0)
    source_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    source_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    scale = panel_width / source_width
    panel_height = int(round(source_height * scale))
    writer = cv2.VideoWriter(
        str(output_path), cv2.VideoWriter_fourcc(*"mp4v"), fps,
        (panel_width * 2, panel_height),
    )
    trails: dict[tuple[str, int, int], deque[np.ndarray]] = defaultdict(
        lambda: deque(maxlen=trail_length)
    )
    for frame, row in enumerate(rows):
        ok, image = capture.read()
        if not ok:
            break
        sync_index = int(row["sync_index"])
        fusion_row = fusion_rows.get(sync_index, {})
        wilor_views = _reported_fusion_views(fusion_row, camera_id)
        truth_panel = image.copy()
        wilor_panel = image.copy()
        for side in range(2):
            truth_points = reference_pixels[frame, side]
            truth_valid = reference_valid[frame, side]
            wilor_points = wilor_views.get(side)
            wilor_valid = (
                np.isfinite(wilor_points).all(axis=1)
                if wilor_points is not None else np.zeros(21, dtype=bool)
            )
            _append_trails(trails, "truth", side, truth_points, truth_valid)
            _append_trails(trails, "wilor", side, wilor_points, wilor_valid)
            for joint in TIP_INDICES:
                _draw_trail(truth_panel, trails[("truth", side, joint)], TRUTH_COLORS[side], 2)
                _draw_trail(wilor_panel, trails[("wilor", side, joint)], WILOR_COLORS[side], 2)
            _draw_trail(truth_panel, trails[("truth", side, -1)], TRUTH_COLORS[side], 5)
            _draw_trail(wilor_panel, trails[("wilor", side, -1)], WILOR_COLORS[side], 5)
            _draw_hand(truth_panel, truth_points, truth_valid, TRUTH_COLORS[side])
            _draw_tip_labels(truth_panel, truth_points, truth_valid, TRUTH_COLORS[side])
            if wilor_points is not None:
                _draw_hand(wilor_panel, wilor_points, wilor_valid, WILOR_COLORS[side])
                _draw_tip_labels(wilor_panel, wilor_points, wilor_valid, WILOR_COLORS[side])
        header_height = 90
        for panel, title in ((truth_panel, "NOKOV ground truth"), (wilor_panel, "WiLoR strict fusion")):
            cv2.rectangle(panel, (0, 0), (source_width, header_height), (12, 14, 20), -1)
            cv2.putText(panel, title, (22, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (245, 245, 245), 2, cv2.LINE_AA)
            cv2.putText(panel, f"sync={sync_index}  trail={trail_length} frames", (22, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (225, 225, 225), 2, cv2.LINE_AA)
        metric_parts = []
        for side in range(2):
            metric = frame_metrics.get((sync_index, side))
            if metric:
                metric_parts.append(
                    f"{SIDES[side][0].upper()}: tip={metric['tip_median_3d_mm']:.1f} mm center={metric['translation_error_mm']:.1f} mm"
                )
        cv2.putText(
            wilor_panel, " | ".join(metric_parts) if metric_parts else "3D metric unavailable",
            (380, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (245, 245, 245), 2, cv2.LINE_AA,
        )
        combined = np.hstack((truth_panel, wilor_panel))
        if scale != 1.0:
            combined = cv2.resize(combined, (panel_width * 2, panel_height), interpolation=cv2.INTER_AREA)
        writer.write(combined)
    capture.release()
    writer.release()


def _plot_fingertip_errors(path: Path, rows: list[dict[str, Any]]) -> None:
    fig, axes = plt.subplots(1, 2, figsize=(13, 5), sharey=True)
    for side, axis in enumerate(axes):
        medians = []
        p95s = []
        for tip in TIP_NAMES:
            values = np.asarray([
                float(row["error_3d_mm"]) for row in rows
                if row["side"] == SIDES[side] and row["fingertip"] == tip
                and row["error_3d_mm"] != ""
            ])
            medians.append(float(np.median(values)) if len(values) else np.nan)
            p95s.append(float(np.percentile(values, 95)) if len(values) else np.nan)
        x = np.arange(len(TIP_NAMES))
        axis.bar(x - 0.18, medians, 0.36, label="median")
        axis.bar(x + 0.18, p95s, 0.36, label="P95")
        axis.set_xticks(x, TIP_NAMES, rotation=20)
        axis.set_title(f"{SIDES[side].title()} hand")
        axis.set_ylabel("3D fingertip error (mm)")
        axis.grid(axis="y", alpha=0.25)
        axis.legend()
    fig.suptitle("WiLoR fingertip error against NOKOV marker proxy")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def _plot_translation_errors(path: Path, rows: list[dict[str, Any]], fps: float) -> None:
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    palette = {"left": "#00a6c8", "right": "#e09b00"}
    for side in SIDES:
        selected = [row for row in rows if row["side"] == side]
        x = np.asarray([int(row["sync_index"]) / fps for row in selected])
        magnitude = np.asarray([float(row["translation_error_mm"]) for row in selected])
        axes[0].plot(x, magnitude, label=side, color=palette[side], linewidth=1.4)
        for component, style in zip(("delta_x_mm", "delta_y_mm", "delta_z_mm"), ("-", "--", ":")):
            values = np.asarray([float(row[component]) for row in selected])
            axes[1].plot(x, values, style, color=palette[side], alpha=0.85, label=f"{side} {component[6].upper()}")
    axes[0].set_ylabel("centroid translation error (mm)")
    axes[0].set_title("Whole-hand translation error magnitude")
    axes[0].grid(alpha=0.25)
    axes[0].legend()
    axes[1].axhline(0.0, color="black", linewidth=0.8)
    axes[1].set_ylabel("signed WiLoR - NOKOV offset (mm)")
    axes[1].set_xlabel("synchronized sequence time (s)")
    axes[1].set_title("Translation bias in raw-IMU/base XYZ")
    axes[1].grid(alpha=0.25)
    axes[1].legend(ncol=3)
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def _plot_camera_trajectories(
    path: Path,
    background: np.ndarray,
    trajectory_rows: list[dict[str, Any]],
) -> None:
    rgb = cv2.cvtColor(background, cv2.COLOR_BGR2RGB)
    fig, axes = plt.subplots(2, 2, figsize=(16, 12), sharex=True, sharey=True)
    systems = (("truth", "NOKOV ground truth"), ("wilor", "WiLoR"))
    plot_colors = {"left": "#00d9ff", "right": "#ffd000"}
    for column, (system, title) in enumerate(systems):
        for row_index, point_kind in enumerate(("fingertips", "center")):
            axis = axes[row_index, column]
            axis.imshow(rgb)
            for side in SIDES:
                if point_kind == "fingertips":
                    names = TIP_NAMES
                else:
                    names = ("center",)
                for name in names:
                    selected = [
                        item for item in trajectory_rows
                        if item["system"] == system and item["side"] == side
                        and item["point"] == name
                    ]
                    x = [float(item["x_px"]) for item in selected]
                    y = [float(item["y_px"]) for item in selected]
                    axis.plot(x, y, color=plot_colors[side], alpha=0.38 if point_kind == "fingertips" else 0.9, linewidth=1.0 if point_kind == "fingertips" else 3.0)
            axis.set_xlim(0, background.shape[1])
            axis.set_ylim(background.shape[0], 0)
            axis.set_title(f"{title}: {'five fingertip paths' if point_kind == 'fingertips' else 'whole-hand centroid path'}")
            axis.set_xlabel("camera2 x (px)")
            axis.set_ylabel("camera2 y (px)")
    fig.suptitle("Synchronized camera-plane trajectories (left=cyan, right=yellow)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def _plot_self_referenced_hand_motion(
    path: Path, rows: list[dict[str, Any]], fps: float,
) -> None:
    fig, axes = plt.subplots(2, 1, figsize=(14, 9), sharex=True)
    for side, axis in zip(SIDES, axes):
        selected = [row for row in rows if row["side"] == side]
        time_s = np.asarray([int(row["sync_index"]) / fps for row in selected])
        gt = np.asarray([float(row["gt_displacement_mm"]) for row in selected])
        wilor = np.asarray([float(row["wilor_displacement_mm"]) for row in selected])
        error = np.asarray([float(row["translation_motion_error_mm"]) for row in selected])
        axis.plot(time_s, gt, label="GT: own centroid displacement", color="#00a6c8", linewidth=1.8)
        axis.plot(time_s, wilor, label="WiLoR: own centroid displacement", color="#d000c8", linewidth=1.5)
        axis.plot(time_s, error, label="motion-vector error", color="#e67e00", linewidth=1.3)
        axis.set_title(f"{side.title()} hand, each system zeroed at its own first valid frame")
        axis.set_ylabel("displacement / error (mm)")
        axis.grid(alpha=0.25)
        axis.legend(ncol=3)
    axes[-1].set_xlabel("synchronized sequence time (s)")
    fig.suptitle("Whole-hand self-referenced translation comparison")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def _plot_self_referenced_fingertip_motion(
    path: Path, rows: list[dict[str, Any]], fps: float,
) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(16, 10))
    for side_index, side in enumerate(SIDES):
        selected = [row for row in rows if row["side"] == side]
        grouped: dict[int, list[dict[str, Any]]] = defaultdict(list)
        for row in selected:
            grouped[int(row["sync_index"])].append(row)
        syncs = sorted(grouped)
        time_s = np.asarray(syncs, dtype=np.float64) / fps
        gt = np.asarray([
            np.median([float(row["gt_displacement_mm"]) for row in grouped[index]])
            for index in syncs
        ])
        wilor = np.asarray([
            np.median([float(row["wilor_displacement_mm"]) for row in grouped[index]])
            for index in syncs
        ])
        error = np.asarray([
            np.median([float(row["fingertip_motion_error_mm"]) for row in grouped[index]])
            for index in syncs
        ])
        top = axes[0, side_index]
        top.plot(time_s, gt, label="GT own fingertip motion", color="#00a6c8", linewidth=1.5)
        top.plot(time_s, wilor, label="WiLoR own fingertip motion", color="#d000c8", linewidth=1.3)
        top.plot(time_s, error, label="trajectory error", color="#e67e00", linewidth=1.1)
        top.set_title(f"{side.title()} hand: median over five fingertips")
        top.set_ylabel("displacement / error (mm)")
        top.grid(alpha=0.25)
        top.legend()

        trajectory_medians = []
        local_pose_medians = []
        articulation_medians = []
        for tip in TIP_NAMES:
            tip_rows = [row for row in selected if row["fingertip"] == tip]
            trajectory_medians.append(float(np.median([
                float(row["fingertip_motion_error_mm"]) for row in tip_rows
            ])))
            local_pose_medians.append(float(np.median([
                float(row["local_pose_error_mm"]) for row in tip_rows
            ])))
            articulation_medians.append(float(np.median([
                float(row["local_articulation_motion_error_mm"]) for row in tip_rows
            ])))
        bottom = axes[1, side_index]
        x = np.arange(len(TIP_NAMES))
        bottom.bar(x - 0.25, trajectory_medians, 0.25, label="self-referenced trajectory")
        bottom.bar(x, local_pose_medians, 0.25, label="tip relative to own center")
        bottom.bar(x + 0.25, articulation_medians, 0.25, label="local articulation motion")
        bottom.set_xticks(x, TIP_NAMES, rotation=20)
        bottom.set_ylabel("median error (mm)")
        bottom.set_xlabel("fingertip")
        bottom.grid(axis="y", alpha=0.25)
        bottom.legend(fontsize=8)
    fig.suptitle("Fingertip motion comparison after independent WiLoR/GT zeroing")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def main() -> int:
    args = parse_args()
    session = args.session_dir.resolve()
    dataset = args.dataset.resolve()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)

    manifest = json.loads((dataset / "manifest.json").read_text(encoding="utf-8"))
    camera = json.loads((dataset / "calibration" / f"{args.camera}.json").read_text(encoding="utf-8"))
    calibration = json.loads(args.calibration_json.read_text(encoding="utf-8"))
    rows = read_csv(dataset / "multiview_frames.csv")[: args.max_frames or None]
    sync = calibration["time"]["base_mapping"]
    timestamps = np.asarray([int(row[f"{args.camera}_timestamp_ns"]) for row in rows])
    target_s = (
        float(sync["a"]) * (timestamps - int(sync["ego_origin_timestamp_ns"])) * 1e-9
        + float(sync["b_s"])
        + float(calibration["time"].get("selected_correction_s", 0.0))
    )
    reference_3d, reference_valid = _marker_reference_in_raw_imu(
        session, target_s, calibration, args.max_interpolation_gap_s
    )
    reference_pixels, reference_pixel_valid = _project_reference(
        reference_3d, reference_valid, camera
    )
    fusion_rows = _load_fusion_rows(args.fusion)

    fingertip_rows: list[dict[str, Any]] = []
    translation_rows: list[dict[str, Any]] = []
    trajectory_rows: list[dict[str, Any]] = []
    predicted_3d_frames = np.full_like(reference_3d, np.nan, dtype=np.float64)
    frame_metrics: dict[tuple[int, int], dict[str, float]] = {}
    for frame, row in enumerate(rows):
        sync_index = int(row["sync_index"])
        fusion_row = fusion_rows.get(sync_index, {})
        fused_3d = _select_fusion_hands(
            fusion_row, camera, reference_pixels[frame], reference_pixel_valid[frame],
            identity_mode="reported", max_hand_radius_m=args.max_fusion_hand_radius_m,
        )
        fused_2d = _reported_fusion_views(fusion_row, args.camera)
        for side in range(2):
            side_name = SIDES[side]
            prediction_3d = fused_3d.get(side)
            prediction_2d = fused_2d.get(side)
            if prediction_3d is not None and prediction_3d.shape == (21, 3):
                predicted_3d_frames[frame, side] = prediction_3d
            tip_3d_values: list[float] = []
            for joint, tip_name in zip(TIP_INDICES, TIP_NAMES):
                error_2d: float | str = ""
                error_3d: float | str = ""
                if (
                    prediction_2d is not None
                    and reference_pixel_valid[frame, side, joint]
                    and np.isfinite(prediction_2d[joint]).all()
                ):
                    error_2d = float(np.linalg.norm(
                        prediction_2d[joint] - reference_pixels[frame, side, joint]
                    ))
                if (
                    prediction_3d is not None
                    and reference_valid[frame, side, joint]
                    and np.isfinite(prediction_3d[joint]).all()
                ):
                    error_3d = float(np.linalg.norm(
                        prediction_3d[joint] - reference_3d[frame, side, joint]
                    ) * 1000.0)
                    tip_3d_values.append(error_3d)
                fingertip_rows.append({
                    "sync_index": sync_index,
                    "timestamp_ns": int(timestamps[frame]),
                    "side": side_name,
                    "joint_index": joint,
                    "fingertip": tip_name,
                    "error_2d_px": error_2d,
                    "error_3d_mm": error_3d,
                })
            translation = None
            if prediction_3d is not None:
                translation = _hand_centroid_translation(
                    reference_3d[frame, side], reference_valid[frame, side],
                    prediction_3d, args.minimum_common_joints,
                )
            if translation is not None:
                delta = translation["delta_mm"]
                translation_rows.append({
                    "sync_index": sync_index,
                    "timestamp_ns": int(timestamps[frame]),
                    "side": side_name,
                    "common_joint_count": translation["common_joint_count"],
                    "delta_x_mm": float(delta[0]),
                    "delta_y_mm": float(delta[1]),
                    "delta_z_mm": float(delta[2]),
                    "translation_error_mm": translation["error_mm"],
                })
                if tip_3d_values:
                    frame_metrics[(sync_index, side)] = {
                        "tip_median_3d_mm": float(np.median(tip_3d_values)),
                        "translation_error_mm": translation["error_mm"],
                    }
            for system, points, valid in (
                ("truth", reference_pixels[frame, side], reference_pixel_valid[frame, side]),
                (
                    "wilor", prediction_2d,
                    np.isfinite(prediction_2d).all(axis=1) if prediction_2d is not None else None,
                ),
            ):
                if points is None or valid is None:
                    continue
                for joint, tip_name in zip(TIP_INDICES, TIP_NAMES):
                    if valid[joint] and np.isfinite(points[joint]).all():
                        trajectory_rows.append({
                            "sync_index": sync_index, "timestamp_ns": int(timestamps[frame]),
                            "system": system, "side": side_name, "point": tip_name,
                            "x_px": float(points[joint, 0]), "y_px": float(points[joint, 1]),
                        })
                use = valid & np.isfinite(points).all(axis=1)
                if np.any(use):
                    center = np.mean(points[use], axis=0)
                    trajectory_rows.append({
                        "sync_index": sync_index, "timestamp_ns": int(timestamps[frame]),
                        "system": system, "side": side_name, "point": "center",
                        "x_px": float(center[0]), "y_px": float(center[1]),
                    })

    sync_indices = [int(row["sync_index"]) for row in rows]
    self_translation_rows, self_fingertip_rows = _self_referenced_motion(
        reference_3d, reference_valid, predicted_3d_frames, timestamps,
        sync_indices, args.minimum_common_joints,
    )

    fingertip_fields = [
        "sync_index", "timestamp_ns", "side", "joint_index", "fingertip",
        "error_2d_px", "error_3d_mm",
    ]
    translation_fields = [
        "sync_index", "timestamp_ns", "side", "common_joint_count",
        "delta_x_mm", "delta_y_mm", "delta_z_mm", "translation_error_mm",
    ]
    trajectory_fields = [
        "sync_index", "timestamp_ns", "system", "side", "point", "x_px", "y_px",
    ]
    self_translation_fields = [
        "sync_index", "timestamp_ns", "side", "baseline_sync_index", "common_joint_count",
        "gt_dx_mm", "gt_dy_mm", "gt_dz_mm", "gt_displacement_mm",
        "wilor_dx_mm", "wilor_dy_mm", "wilor_dz_mm", "wilor_displacement_mm",
        "error_dx_mm", "error_dy_mm", "error_dz_mm", "translation_motion_error_mm",
    ]
    self_fingertip_fields = [
        "sync_index", "timestamp_ns", "side", "joint_index", "fingertip",
        "baseline_sync_index", "gt_dx_mm", "gt_dy_mm", "gt_dz_mm",
        "gt_displacement_mm", "wilor_dx_mm", "wilor_dy_mm", "wilor_dz_mm",
        "wilor_displacement_mm", "error_dx_mm", "error_dy_mm", "error_dz_mm",
        "fingertip_motion_error_mm", "local_pose_error_mm",
        "local_articulation_motion_error_mm",
    ]
    _write_csv(output / "fingertip_errors.csv", fingertip_rows, fingertip_fields)
    _write_csv(output / "hand_translation_errors.csv", translation_rows, translation_fields)
    _write_csv(output / "camera2_trajectories.csv", trajectory_rows, trajectory_fields)
    _write_csv(
        output / "self_referenced_hand_translation.csv",
        self_translation_rows, self_translation_fields,
    )
    _write_csv(
        output / "self_referenced_fingertip_motion.csv",
        self_fingertip_rows, self_fingertip_fields,
    )

    video_path = dataset / "cameras" / camera["camera_id"] / manifest["storage"]["video_filename"]
    capture = cv2.VideoCapture(str(video_path))
    fps = float(capture.get(cv2.CAP_PROP_FPS) or 30.0)
    middle_index = len(rows) // 2
    capture.set(cv2.CAP_PROP_POS_FRAMES, middle_index)
    ok, background = capture.read()
    capture.release()
    if not ok:
        background = np.zeros((camera["image_size"][1], camera["image_size"][0], 3), dtype=np.uint8)

    _plot_fingertip_errors(output / "fingertip_error_summary.png", fingertip_rows)
    _plot_translation_errors(output / "hand_translation_error_timeline.png", translation_rows, fps)
    _plot_camera_trajectories(output / "camera2_trajectory_overview.png", background, trajectory_rows)
    _plot_self_referenced_hand_motion(
        output / "self_referenced_hand_translation.png", self_translation_rows, fps
    )
    _plot_self_referenced_fingertip_motion(
        output / "self_referenced_fingertip_motion.png", self_fingertip_rows, fps
    )
    _render_video(
        output / "nokov_wilor_synchronized_dual_view.mp4", video_path, rows,
        reference_pixels, reference_pixel_valid, fusion_rows, frame_metrics,
        args.camera, args.trail_length, args.panel_width,
    )

    fingertip_summary: dict[str, Any] = {}
    for side in SIDES:
        fingertip_summary[side] = {}
        for tip in TIP_NAMES:
            selected = [row for row in fingertip_rows if row["side"] == side and row["fingertip"] == tip]
            fingertip_summary[side][tip] = {
                "2d": _finite_summary([
                    float(row["error_2d_px"]) for row in selected if row["error_2d_px"] != ""
                ], "px"),
                "3d": _finite_summary([
                    float(row["error_3d_mm"]) for row in selected if row["error_3d_mm"] != ""
                ], "mm"),
            }
    translation_summary: dict[str, Any] = {}
    for side in SIDES:
        selected = [row for row in translation_rows if row["side"] == side]
        component_bias = {}
        for axis in "xyz":
            values = np.asarray([float(row[f"delta_{axis}_mm"]) for row in selected])
            component_bias[axis] = {
                "mean_mm": float(np.mean(values)) if len(values) else None,
                "median_mm": float(np.median(values)) if len(values) else None,
            }
        translation_summary[side] = {
            "magnitude": _finite_summary(
                [float(row["translation_error_mm"]) for row in selected], "mm"
            ),
            "signed_bias_raw_imu_xyz": component_bias,
        }
    all_tip_2d = [float(row["error_2d_px"]) for row in fingertip_rows if row["error_2d_px"] != ""]
    all_tip_3d = [float(row["error_3d_mm"]) for row in fingertip_rows if row["error_3d_mm"] != ""]
    all_translation = [float(row["translation_error_mm"]) for row in translation_rows]
    self_fingertip_summary: dict[str, Any] = {}
    self_translation_summary: dict[str, Any] = {}
    for side in SIDES:
        side_tip_rows = [row for row in self_fingertip_rows if row["side"] == side]
        self_fingertip_summary[side] = {
            tip: {
                "self_referenced_trajectory": _finite_summary([
                    float(row["fingertip_motion_error_mm"])
                    for row in side_tip_rows if row["fingertip"] == tip
                ], "mm"),
                "relative_to_own_hand_center": _finite_summary([
                    float(row["local_pose_error_mm"])
                    for row in side_tip_rows if row["fingertip"] == tip
                ], "mm"),
                "self_referenced_local_articulation": _finite_summary([
                    float(row["local_articulation_motion_error_mm"])
                    for row in side_tip_rows if row["fingertip"] == tip
                ], "mm"),
            }
            for tip in TIP_NAMES
        }
        side_translation_rows = [
            row for row in self_translation_rows if row["side"] == side
        ]
        self_translation_summary[side] = _finite_summary([
            float(row["translation_motion_error_mm"])
            for row in side_translation_rows
        ], "mm")
    all_self_tip_motion = [
        float(row["fingertip_motion_error_mm"]) for row in self_fingertip_rows
    ]
    all_local_tip_pose = [
        float(row["local_pose_error_mm"]) for row in self_fingertip_rows
    ]
    all_local_articulation_motion = [
        float(row["local_articulation_motion_error_mm"])
        for row in self_fingertip_rows
    ]
    all_self_translation = [
        float(row["translation_motion_error_mm"]) for row in self_translation_rows
    ]
    report = {
        "schema": "wilor_nokov_motion_analysis_v2",
        "status": "ok",
        "definitions": {
            "primary_fingertip_motion": "WiLoR and GT fingertip trajectories are each zeroed at their own first valid fingertip position; the metric is the Euclidean difference between those two displacement vectors.",
            "primary_whole_hand_translation_motion": f"WiLoR and GT hand centroids are computed independently from the same common valid joints (minimum {args.minimum_common_joints}) and each zeroed at its own first valid centroid; the metric compares their displacement vectors.",
            "local_fingertip_pose": "Each fingertip is first expressed relative to its own system's hand centroid, then WiLoR and GT local vectors are compared. This removes whole-hand translation from fingertip pose error.",
            "local_articulation_motion": "The fingertip-relative-to-centroid vectors are additionally zeroed at their own first valid values before their changes are compared.",
            "auxiliary_absolute_error": "Direct same-frame WiLoR-to-GT distance retained only for projection/alignment diagnosis; it mixes fixed offsets, whole-hand translation, and local pose error.",
            "important_limitation": "NOKOV marker centers are optical proxies, not exact anatomical joint centers.",
        },
        "inputs": {
            "session": str(session), "dataset": str(dataset), "camera": args.camera,
            "fusion": str(args.fusion.resolve()), "calibration": str(args.calibration_json.resolve()),
            "frame_count": len(rows), "video_fps": fps,
        },
        "metrics": {
            "primary_self_referenced_motion": {
                "all_fingertip_trajectory_error": _finite_summary(
                    all_self_tip_motion, "mm"
                ),
                "all_whole_hand_translation_error": _finite_summary(
                    all_self_translation, "mm"
                ),
                "all_local_fingertip_pose_error": _finite_summary(
                    all_local_tip_pose, "mm"
                ),
                "all_local_articulation_motion_error": _finite_summary(
                    all_local_articulation_motion, "mm"
                ),
                "fingertips_by_side_and_finger": self_fingertip_summary,
                "whole_hand_translation_by_side": self_translation_summary,
            },
            "auxiliary_absolute_alignment": {
                "all_fingertips_2d": _finite_summary(all_tip_2d, "px"),
                "all_fingertips_3d": _finite_summary(all_tip_3d, "mm"),
                "fingertips_by_side_and_finger": fingertip_summary,
                "whole_hand_centroid_absolute_distance_all": _finite_summary(
                    all_translation, "mm"
                ),
                "whole_hand_centroid_absolute_distance_by_side": translation_summary,
            },
        },
        "files": {
            "dual_view_video": "nokov_wilor_synchronized_dual_view.mp4",
            "fingertip_plot": "fingertip_error_summary.png",
            "translation_plot": "hand_translation_error_timeline.png",
            "trajectory_plot": "camera2_trajectory_overview.png",
            "fingertip_csv": "fingertip_errors.csv",
            "translation_csv": "hand_translation_errors.csv",
            "trajectory_csv": "camera2_trajectories.csv",
            "self_referenced_fingertip_plot": "self_referenced_fingertip_motion.png",
            "self_referenced_hand_translation_plot": "self_referenced_hand_translation.png",
            "self_referenced_fingertip_csv": "self_referenced_fingertip_motion.csv",
            "self_referenced_hand_translation_csv": "self_referenced_hand_translation.csv",
        },
    }
    report_path = output / "motion_metrics.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "status": "ok",
        "primary_self_referenced_motion": report["metrics"]["primary_self_referenced_motion"],
        "report": str(report_path),
        "video": str(output / report["files"]["dual_view_video"]),
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
