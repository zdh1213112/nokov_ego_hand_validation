#!/usr/bin/env python3
"""Evaluate WiLoR 2-D/3-D hand poses against synchronized NOKOV markers."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from diagnose_nokov_coordinate_chain import inverse
from render_nokov_wilor_camera_alignment import (
    interpolate_markers,
    load_marker_tracks,
    project_double_sphere,
    read_csv,
    transform_points,
)
from synchronize_ego_imu_nokov import interpolate_rigid_poses, read_nokov_poses


JOINT_NAMES = (
    "wrist",
    "thumb_cmc", "thumb_mcp", "thumb_ip", "thumb_tip",
    "index_mcp", "index_pip", "index_dip", "index_tip",
    "middle_mcp", "middle_pip", "middle_dip", "middle_tip",
    "ring_mcp", "ring_pip", "ring_dip", "ring_tip",
    "pinky_mcp", "pinky_pip", "pinky_dip", "pinky_tip",
)
# The captured left MarkerSet descriptor mislabels part of the thumb/index
# sequence.  These side-specific permutations are based on the projected
# physical ball positions, not on the unreliable left descriptor strings.
# The right-hand order deliberately remains the original, visually verified
# WristM + five named chains mapping.
LEFT_MARKER_INDEX_BY_JOINT = np.asarray(
    [0, 4, 8, 6, 7, 9, 10, 11, 5, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23],
    dtype=np.int64,
)
RIGHT_MARKER_INDEX_BY_JOINT = np.asarray(
    [0, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23],
    dtype=np.int64,
)
MARKER_INDEX_BY_SIDE_JOINT = (
    LEFT_MARKER_INDEX_BY_JOINT,
    RIGHT_MARKER_INDEX_BY_JOINT,
)
MARKER_NAME_BY_JOINT = (
    "HandOffset",
    "FingerThumb1", "FingerThumb2", "FingerThumb3", "FingerThumb4",
    "FingerIndex1", "FingerIndex2", "FingerIndex3", "FingerIndex4",
    "FingerMiddle1", "FingerMiddle2", "FingerMiddle3", "FingerMiddle4",
    "FingerRing1", "FingerRing2", "FingerRing3", "FingerRing4",
    "FingerPinky1", "FingerPinky2", "FingerPinky3", "FingerPinky4",
)
SIDES = ("left", "right")
SIDE_TO_INDEX = {"left": 0, "right": 1}
HAND_EDGES = (
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (0, 9), (9, 10), (10, 11), (11, 12),
    (0, 13), (13, 14), (14, 15), (15, 16),
    (0, 17), (17, 18), (18, 19), (19, 20),
)
ANGLE_TRIPLES = (
    ("thumb_mcp_bend", 1, 0, 2), ("thumb_ip_bend", 2, 1, 3),
    ("index_mcp_bend", 5, 0, 6), ("index_pip_bend", 6, 5, 7), ("index_dip_bend", 7, 6, 8),
    ("middle_mcp_bend", 9, 0, 10), ("middle_pip_bend", 10, 9, 11), ("middle_dip_bend", 11, 10, 12),
    ("ring_mcp_bend", 13, 0, 14), ("ring_pip_bend", 14, 13, 15), ("ring_dip_bend", 15, 14, 16),
    ("pinky_mcp_bend", 17, 0, 18), ("pinky_pip_bend", 18, 17, 19), ("pinky_dip_bend", 19, 18, 20),
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True, type=Path)
    parser.add_argument("--dataset", required=True, type=Path)
    parser.add_argument("--camera", default="camera2")
    parser.add_argument("--calibration-json", required=True, type=Path)
    parser.add_argument("--predictions", required=True, type=Path)
    parser.add_argument("--fusion", type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument(
        "--max-fusion-hand-radius-m", type=float, default=0.35,
        help=(
            "exclude triangulated joints farther than this from the fused wrist; "
            "guards against low-parallax finite-depth outliers"
        ),
    )
    parser.add_argument("--render-video", action="store_true")
    parser.add_argument(
        "--fusion-identity-mode", choices=("reported", "lateral", "oracle"), default="reported",
        help=(
            "reported evaluates fusion side labels; lateral assigns larger raw-IMU X "
            "to physical left without truth; oracle is diagnostic-only NOKOV reassignment"
        ),
    )
    return parser.parse_args()


def _head_pose(position_mm: np.ndarray, quaternion_xyzw: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = Rotation.from_quat(quaternion_xyzw).as_matrix()
    result[:3, 3] = position_mm * 0.001
    return result


def _linear_interpolate_points(
    source_t: np.ndarray, source_points: np.ndarray, source_valid: np.ndarray,
    target_t: np.ndarray, max_gap_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    output = np.full((len(target_t),) + source_points.shape[1:], np.nan, dtype=np.float64)
    valid = np.zeros((len(target_t),) + source_valid.shape[1:], dtype=bool)
    for index, value in enumerate(target_t):
        right = int(np.searchsorted(source_t, value, side="left"))
        if right <= 0 or right >= len(source_t):
            continue
        left = right - 1
        alpha = float((value - source_t[left]) / (source_t[right] - source_t[left]))
        if source_t[right] - source_t[left] > max_gap_s:
            continue
        use = source_valid[left] & source_valid[right]
        output[index, use] = (
            (1.0 - alpha) * source_points[left, use]
            + alpha * source_points[right, use]
        )
        valid[index] = use
    return output, valid


def _load_skeleton_world(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    names = {
        "LeftHand": 0, "LeftHandThumb0": 1, "LeftHandThumb1": 2,
        "LeftHandThumb2": 3, "LeftHandThumb3": 4,
        "LeftHandIndex0": 5, "LeftHandIndex1": 6, "LeftHandIndex2": 7, "LeftHandIndex3": 8,
        "LeftHandMiddle0": 9, "LeftHandMiddle1": 10, "LeftHandMiddle2": 11, "LeftHandMiddle3": 12,
        "LeftHandRing0": 13, "LeftHandRing1": 14, "LeftHandRing2": 15, "LeftHandRing3": 16,
        "LeftHandPinky0": 17, "LeftHandPinky1": 18, "LeftHandPinky2": 19, "LeftHandPinky3": 20,
        "RightHand": 0, "RightHandThumb0": 1, "RightHandThumb1": 2,
        "RightHandThumb2": 3, "RightHandThumb3": 4,
        "RightHandIndex0": 5, "RightHandIndex1": 6, "RightHandIndex2": 7, "RightHandIndex3": 8,
        "RightHandMiddle0": 9, "RightHandMiddle1": 10, "RightHandMiddle2": 11, "RightHandMiddle3": 12,
        "RightHandRing0": 13, "RightHandRing1": 14, "RightHandRing2": 15, "RightHandRing3": 16,
        "RightHandPinky0": 17, "RightHandPinky1": 18, "RightHandPinky2": 19, "RightHandPinky3": 20,
    }
    rows_by_time: dict[int, np.ndarray] = {}
    valid_by_time: dict[int, np.ndarray] = {}
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        for row in reader:
            segment = row["segment_name"]
            if segment not in names:
                continue
            timestamp = int(row["device_timestamp_raw"])
            side = 0 if row["skeleton_name"].endswith("Left") else 1
            if timestamp not in rows_by_time:
                rows_by_time[timestamp] = np.full((2, 21, 3), np.nan, dtype=np.float64)
                valid_by_time[timestamp] = np.zeros((2, 21), dtype=bool)
            joint = names[segment]
            numeric = int(row.get("valid_numeric", "0")) == 1
            values = np.asarray([float(row[axis]) for axis in ("x_mm", "y_mm", "z_mm")]) * 0.001
            if numeric and np.isfinite(values).all():
                rows_by_time[timestamp][side, joint] = values
                valid_by_time[timestamp][side, joint] = True
    timestamps = np.asarray(sorted(rows_by_time), dtype=np.int64)
    points = np.asarray([rows_by_time[int(t)] for t in timestamps])
    valid = np.asarray([valid_by_time[int(t)] for t in timestamps])
    return timestamps, points, valid


def _marker_reference_in_raw_imu(
    session: Path, target_s: np.ndarray, calibration: dict[str, Any], max_gap_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    origin_raw = int(calibration["time"]["base_mapping"]["nokov_origin_timestamp_raw"])
    scale = float(calibration["time"]["base_mapping"]["nokov_seconds_per_timestamp_unit"])
    rigid_t_raw, rigid_frames, rigid_position, rigid_quaternion = read_nokov_poses(
        session / "nokov" / "nokov_rigid_bodies.csv", "head_rigidbody", "device_timestamp_raw"
    )
    marker_t_raw, marker_world, marker_valid, marker_names = load_marker_tracks(
        session / "nokov" / "nokov_markers.csv"
    )
    rigid_t = (rigid_t_raw - origin_raw).astype(np.float64) * scale
    marker_t = (marker_t_raw - origin_raw).astype(np.float64) * scale
    marker_at_target, marker_valid_at_target, _ = interpolate_markers(
        marker_t, marker_world, marker_valid, target_s, max_gap_s
    )
    rigid = interpolate_rigid_poses(
        rigid_t, rigid_frames, rigid_position, rigid_quaternion, target_s, max_gap_s
    )
    body_points = np.full_like(marker_at_target, np.nan, dtype=np.float64)
    body_valid = marker_valid_at_target.copy()
    for index in range(len(target_s)):
        if not rigid["valid"][index]:
            body_valid[index] = False
            continue
        pose = _head_pose(rigid["position_mm"][index], rigid["quaternion_xyzw"][index])
        world_to_body = inverse(pose)
        for side in (0, 1):
            use = body_valid[index, side]
            body_points[index, side, use] = transform_points(
                world_to_body, marker_at_target[index, side, use] * 0.001
            )
    t_raw_imu_head = np.asarray(
        calibration["final"]["T_raw_imu_head_rigidbody"], dtype=np.float64
    )
    # This is an optical marker proxy, not exact anatomical joint ground truth.
    # Keep the marker names from the stream in the load path so descriptor
    # ordering changes cannot pass unnoticed during diagnostics.
    raw_points = np.full((len(target_s), 2, 21, 3), np.nan, dtype=np.float64)
    raw_valid = np.zeros((len(target_s), 2, 21), dtype=bool)
    for frame in range(len(target_s)):
        for side in (0, 1):
            selected = MARKER_INDEX_BY_SIDE_JOINT[side]
            use = body_valid[frame, side, selected]
            if np.any(use):
                raw_points[frame, side, use] = transform_points(
                    t_raw_imu_head, body_points[frame, side, selected[use]]
                )
                raw_valid[frame, side, use] = True
    return raw_points, raw_valid


def _load_prediction_rows(path: Path) -> dict[int, dict[str, Any]]:
    result = {}
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            if line.strip():
                row = json.loads(line)
                result[int(row["sync_index"])] = row
    return result


def _select_prediction_hands(
    row: dict[str, Any], reference_pixels: np.ndarray, reference_valid: np.ndarray,
) -> dict[int, np.ndarray]:
    """Choose at most one WiLoR hypothesis per detector box by image geometry."""
    candidates = [
        hand for hand in row.get("hands", [])
        if np.asarray(hand.get("joints_2d", [])).shape == (21, 2)
    ]
    if not candidates:
        return {}
    best: tuple[int, float, dict[int, np.ndarray]] | None = None
    choices = [-1] + list(range(len(candidates)))
    for left_choice in choices:
        for right_choice in choices:
            selected_choices = (left_choice, right_choice)
            selected = [choice for choice in selected_choices if choice >= 0]
            if len({int(candidates[choice].get("detection_index", choice)) for choice in selected}) != len(selected):
                continue
            result: dict[int, np.ndarray] = {}
            costs: list[float] = []
            for side, choice in enumerate(selected_choices):
                if choice < 0:
                    continue
                points = np.asarray(candidates[choice]["joints_2d"], dtype=np.float64)
                use = reference_valid[side] & np.isfinite(points).all(axis=1)
                if not np.any(use):
                    continue
                cost = float(np.median(np.linalg.norm(points[use] - reference_pixels[side, use], axis=1)))
                # A detector box is not assigned to a physical hand when its
                # best hypothesis is still far from the NOKOV reference.
                if cost > 120.0:
                    continue
                result[side] = points
                costs.append(cost)
            score = float(np.mean(costs)) if costs else float("inf")
            candidate = (len(result), -score, result)
            if best is None or candidate[:2] > best[:2]:
                best = candidate
    return best[2] if best is not None else {}


def _select_fusion_hands(
    row: dict[str, Any], camera: dict[str, Any],
    reference_pixels: np.ndarray, reference_valid: np.ndarray,
    identity_mode: str = "reported",
    max_hand_radius_m: float = 0.35,
) -> dict[int, np.ndarray]:
    # Formal fusion output already carries its associated physical identity.
    # Consume it directly so NOKOV truth cannot silently repair a left/right
    # swap during evaluation.  The geometric branch below is only a fallback
    # for legacy fusion files without a side field.
    reported: dict[int, np.ndarray] = {}
    valid_reported = True
    for hand in row.get("hands", []):
        points = np.asarray(hand.get("joints_base_m", []), dtype=np.float64)
        side = hand.get("side")
        if points.shape != (21, 3) or side is None or int(side) not in (0, 1):
            valid_reported = False
            continue
        points = points.copy()
        support = np.asarray(hand.get("inlier_view_counts", []), dtype=np.int64)
        if support.shape == (21,):
            points[support < 2] = np.nan
        if np.isfinite(points[0]).all():
            radius = np.linalg.norm(points - points[0], axis=1)
            points[np.isfinite(radius) & (radius > max_hand_radius_m)] = np.nan
        side = int(side)
        if side in reported:
            valid_reported = False
            break
        reported[side] = points
    if identity_mode == "reported" and valid_reported and reported:
        return reported
    if identity_mode == "lateral" and len(reported) == 2:
        ordered = sorted(reported.values(), key=lambda points: float(points[0, 0]), reverse=True)
        return {0: ordered[0], 1: ordered[1]}
    candidates = [
        np.asarray(hand.get("joints_base_m", []), dtype=np.float64)
        for hand in row.get("hands", [])
        if np.asarray(hand.get("joints_base_m", [])).shape == (21, 3)
    ]
    if not candidates:
        return {}
    camera_from_base = inverse(np.asarray(camera["T_base_camera"], dtype=np.float64))
    candidate_pixels = []
    for points in candidates:
        pixels, valid = project_double_sphere(
            camera, transform_points(camera_from_base, points)
        )
        candidate_pixels.append((pixels, valid))
    best: tuple[int, float, dict[int, np.ndarray]] | None = None
    choices = [-1] + list(range(len(candidates)))
    for left_choice in choices:
        for right_choice in choices:
            selected = [choice for choice in (left_choice, right_choice) if choice >= 0]
            if len(set(selected)) != len(selected):
                continue
            result: dict[int, np.ndarray] = {}
            costs: list[float] = []
            for side, choice in enumerate((left_choice, right_choice)):
                if choice < 0:
                    continue
                pixels, valid = candidate_pixels[choice]
                use = reference_valid[side] & valid & np.isfinite(pixels).all(axis=1)
                if not np.any(use):
                    continue
                cost = float(np.median(np.linalg.norm(pixels[use] - reference_pixels[side, use], axis=1)))
                if cost > 200.0:
                    continue
                result[side] = candidates[choice]
                costs.append(cost)
            score = float(np.mean(costs)) if costs else float("inf")
            candidate = (len(result), -score, result)
            if best is None or candidate[:2] > best[:2]:
                best = candidate
    return best[2] if best is not None else {}


def _load_fusion_rows(path: Path | None) -> dict[int, dict[str, Any]]:
    if path is None:
        return {}
    result = {}
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            if line.strip():
                row = json.loads(line)
                result[int(row["sync_index"])] = row
    return result


def _angle(parent: np.ndarray, joint: np.ndarray, child: np.ndarray) -> float:
    first = parent - joint
    second = child - joint
    denominator = np.linalg.norm(first) * np.linalg.norm(second)
    if denominator <= 1e-12:
        return float("nan")
    cosine = np.clip(float(np.dot(first, second) / denominator), -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


def _angles(points: np.ndarray, valid: np.ndarray) -> dict[str, float]:
    return {
        name: _angle(points[parent], points[joint], points[child])
        if valid[[parent, joint, child]].all() else float("nan")
        for name, joint, parent, child in ANGLE_TRIPLES
    }


def _pck(errors: np.ndarray, threshold: float) -> float | None:
    return float(np.mean(errors <= threshold)) if len(errors) else None


def _rigid_aligned_error(reference: np.ndarray, prediction: np.ndarray) -> float:
    center_ref = reference.mean(axis=0)
    center_pred = prediction.mean(axis=0)
    ref = reference - center_ref
    pred = prediction - center_pred
    covariance = pred.T @ ref
    u, _s, vh = np.linalg.svd(covariance)
    rotation = u @ vh
    if np.linalg.det(rotation) < 0:
        u[:, -1] *= -1.0
        rotation = u @ vh
    aligned = pred @ rotation + center_ref
    return float(np.linalg.norm(aligned - reference, axis=1).mean())


def _summary(errors: list[float], unit: str) -> dict[str, Any]:
    values = np.asarray(errors, dtype=np.float64)
    values = values[np.isfinite(values)]
    if not len(values):
        return {"count": 0, f"median_{unit}": None, f"p95_{unit}": None}
    return {
        "count": int(len(values)),
        f"mean_{unit}": float(values.mean()),
        f"median_{unit}": float(np.median(values)),
        f"p95_{unit}": float(np.percentile(values, 95)),
        f"max_{unit}": float(values.max()),
        "pck_5": _pck(values, 5.0),
        "pck_10": _pck(values, 10.0),
        "pck_20": _pck(values, 20.0),
        "pck_30": _pck(values, 30.0),
    }


def _write_csv(path: Path, rows: list[dict[str, Any]], fields: list[str]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _draw_hand(image: np.ndarray, points: np.ndarray, valid: np.ndarray, color: tuple[int, int, int]) -> None:
    finite = valid & np.isfinite(points).all(axis=1)
    for start, end in HAND_EDGES:
        if finite[start] and finite[end]:
            cv2.line(image, tuple(np.rint(points[start]).astype(int)), tuple(np.rint(points[end]).astype(int)), color, 2, cv2.LINE_AA)
    for index in np.flatnonzero(finite):
        center = tuple(np.rint(points[index]).astype(int))
        cv2.circle(image, center, 5, color, -1, cv2.LINE_AA)
        cv2.circle(image, center, 7, (10, 10, 10), 1, cv2.LINE_AA)


def _draw_reference_hand(
    image: np.ndarray, points: np.ndarray, valid: np.ndarray,
    color: tuple[int, int, int],
) -> None:
    finite = valid & np.isfinite(points).all(axis=1)
    rounded = np.rint(np.nan_to_num(points)).astype(np.int32)
    for start, end in HAND_EDGES:
        if finite[start] and finite[end]:
            cv2.line(
                image, tuple(rounded[start]), tuple(rounded[end]),
                color, 3, cv2.LINE_AA,
            )
    for joint in np.flatnonzero(finite):
        center = tuple(rounded[joint])
        cv2.circle(image, center, 5, color, -1, cv2.LINE_AA)
        cv2.circle(image, center, 7, (10, 10, 10), 1, cv2.LINE_AA)


def _render_video(
    output: Path, dataset: Path, manifest: dict[str, Any], rows: list[dict[str, str]],
    camera: dict[str, Any], reference_pixels: np.ndarray, reference_valid: np.ndarray,
    predictions: dict[int, dict[str, Any]], frame_errors: dict[int, dict[int, float]],
) -> str:
    video_path = dataset / "cameras" / camera["camera_id"] / manifest["storage"]["video_filename"]
    capture = cv2.VideoCapture(str(video_path))
    fps = float(capture.get(cv2.CAP_PROP_FPS) or 30.0)
    width, height = camera["image_size"]
    result_path = output / "nokov_wilor_2d_evaluation.mp4"
    writer = cv2.VideoWriter(str(result_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
    for index in range(len(rows)):
        ok, image = capture.read()
        if not ok:
            break
        canvas = image.copy()
        selected_predictions = _select_prediction_hands(
            predictions.get(int(rows[index]["sync_index"]), {}),
            reference_pixels[index],
            np.isfinite(reference_pixels[index]).all(axis=2),
        )
        for side in (0, 1):
            _draw_reference_hand(
                canvas, reference_pixels[index, side], reference_valid[index, side],
                (255, 220, 0) if side == 0 else (0, 220, 255),
            )
            points = selected_predictions.get(side)
            if points is not None:
                valid = np.isfinite(points).all(axis=1) if points.shape == (21, 2) else np.zeros(21, dtype=bool)
                _draw_hand(canvas, points, valid, (255, 0, 220) if side == 0 else (0, 140, 255))
        cv2.rectangle(canvas, (0, 0), (width, 70), (12, 14, 20), -1)
        values = [v for v in frame_errors.get(int(rows[index]["sync_index"]), {}).values() if np.isfinite(v)]
        text = f"NOKOV truth: left=cyan right=yellow | WiLoR: left=magenta right=orange | sync={rows[index]['sync_index']}"
        cv2.putText(canvas, text, (15, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (245, 245, 245), 2, cv2.LINE_AA)
        cv2.putText(canvas, f"2D joint median={np.median(values):.1f}px" if values else "2D joint median=N/A", (15, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (245, 245, 245), 2, cv2.LINE_AA)
        writer.write(canvas)
    capture.release()
    writer.release()
    return result_path.name


def main() -> int:
    args = parse_args()
    session = args.session_dir.resolve()
    dataset = args.dataset.resolve()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((dataset / "manifest.json").read_text(encoding="utf-8"))
    camera = json.loads((dataset / "calibration" / f"{args.camera}.json").read_text(encoding="utf-8"))
    rows = read_csv(dataset / "multiview_frames.csv")[: args.max_frames or None]
    calibration = json.loads(args.calibration_json.read_text(encoding="utf-8"))
    sync = calibration["time"]["base_mapping"]
    image_timestamps = np.asarray([int(row[f"{args.camera}_timestamp_ns"]) for row in rows])
    target_s = float(sync["a"]) * (image_timestamps - int(sync["ego_origin_timestamp_ns"])) * 1e-9 + float(sync["b_s"])
    target_s += float(calibration["time"].get("selected_correction_s", 0.0))
    reference_raw, reference_valid = _marker_reference_in_raw_imu(session, target_s, calibration, args.max_interpolation_gap_s)
    camera_from_raw = inverse(np.asarray(camera["T_base_camera"], dtype=np.float64))
    reference_pixels = np.full((len(rows), 2, 21, 2), np.nan)
    reference_pixel_valid = np.zeros((len(rows), 2, 21), dtype=bool)
    for frame in range(len(rows)):
        for side in (0, 1):
            use = reference_valid[frame, side]
            if np.any(use):
                camera_points = transform_points(camera_from_raw, reference_raw[frame, side, use])
                pixels, valid = project_double_sphere(camera, camera_points)
                selected = np.flatnonzero(use)
                reference_pixels[frame, side, selected[valid]] = pixels[valid]
                reference_pixel_valid[frame, side, selected[valid]] = True
    prediction_rows = _load_prediction_rows(args.predictions)
    fusion_rows = _load_fusion_rows(args.fusion)
    frame_rows: list[dict[str, Any]] = []
    joint_rows: list[dict[str, Any]] = []
    angle_rows: list[dict[str, Any]] = []
    frame_errors: dict[int, dict[int, float]] = {}
    abs_errors: list[float] = []
    root_errors: list[float] = []
    aligned_errors: list[float] = []
    pixel_errors: list[float] = []
    angle_error_values: dict[str, list[float]] = {name: [] for name, *_ in ANGLE_TRIPLES}
    pixel_errors_by_side: dict[str, list[float]] = {side: [] for side in SIDES}
    abs_errors_by_side: dict[str, list[float]] = {side: [] for side in SIDES}
    valid_reference_frames = 0
    prediction_hand_count = 0
    fusion_hand_count = 0
    for frame, row in enumerate(rows):
        sync_index = int(row["sync_index"])
        pred_row = prediction_rows.get(sync_index, {})
        pred_by_side = _select_prediction_hands(
            pred_row, reference_pixels[frame], reference_pixel_valid[frame]
        )
        fusion_by_side = _select_fusion_hands(
            fusion_rows.get(sync_index, {}), camera,
            reference_pixels[frame], reference_pixel_valid[frame],
            args.fusion_identity_mode,
            args.max_fusion_hand_radius_m,
        )
        pixel_frame_values: list[float] = []
        frame_3d_values: list[float] = []
        frame_root_values: list[float] = []
        frame_aligned_values: list[float] = []
        frame_angle_values: list[float] = []
        if np.any(reference_valid[frame]):
            valid_reference_frames += 1
        for side in (0, 1):
            side_name = SIDES[side]
            reference_3d = reference_raw[frame, side]
            reference_2d = reference_pixels[frame, side]
            use_ref_3d = reference_valid[frame, side]
            use_ref_2d = reference_pixel_valid[frame, side]
            predicted_2d = pred_by_side.get(side)
            if predicted_2d is not None and predicted_2d.shape == (21, 2):
                prediction_hand_count += 1
                use = use_ref_2d & np.isfinite(predicted_2d).all(axis=1)
                values = np.linalg.norm(predicted_2d[use] - reference_2d[use], axis=1)
                pixel_errors.extend(values.tolist())
                pixel_errors_by_side[side_name].extend(values.tolist())
                pixel_frame_values.extend(values.tolist())
                for joint, value in zip(np.flatnonzero(use), values):
                    joint_rows.append({"sync_index": sync_index, "side": side_name, "joint_index": int(joint), "joint_name": JOINT_NAMES[joint], "error_2d_px": float(value)})
            predicted_3d = fusion_by_side.get(side)
            if predicted_3d is not None and predicted_3d.shape == (21, 3):
                fusion_hand_count += 1
                use = use_ref_3d & np.isfinite(predicted_3d).all(axis=1)
                if np.any(use):
                    values = np.linalg.norm(predicted_3d[use] - reference_3d[use], axis=1) * 1000.0
                    abs_errors.extend(values.tolist())
                    abs_errors_by_side[side_name].extend(values.tolist())
                    frame_3d_values.extend(values.tolist())
                    root_values = np.linalg.norm((predicted_3d[use] - predicted_3d[0]) - (reference_3d[use] - reference_3d[0]), axis=1) * 1000.0 if use[0] else np.full(np.count_nonzero(use), np.nan)
                    root_errors.extend(root_values[np.isfinite(root_values)].tolist())
                    frame_root_values.extend(root_values[np.isfinite(root_values)].tolist())
                    indices = np.flatnonzero(use)
                    for joint, value in zip(indices, values):
                        joint_rows.append({"sync_index": sync_index, "side": side_name, "joint_index": int(joint), "joint_name": JOINT_NAMES[joint], "error_3d_mm": float(value)})
                    if np.count_nonzero(use) >= 6:
                        aligned = _rigid_aligned_error(reference_3d[use], predicted_3d[use]) * 1000.0
                        aligned_errors.append(aligned)
                        frame_aligned_values.append(aligned)
                    ref_angles = _angles(reference_3d, use_ref_3d)
                    pred_angles = _angles(predicted_3d, use)
                    for name in angle_error_values:
                        if np.isfinite(ref_angles[name]) and np.isfinite(pred_angles[name]):
                            error = abs(pred_angles[name] - ref_angles[name])
                            angle_error_values[name].append(error)
                            frame_angle_values.append(error)
                            angle_rows.append({"sync_index": sync_index, "side": side_name, "angle_name": name, "nokov_deg": ref_angles[name], "wilor_deg": pred_angles[name], "absolute_error_deg": error})
        frame_errors[sync_index] = {"2d": float(np.median(pixel_frame_values)) if pixel_frame_values else float("nan"), "3d": float(np.median(frame_3d_values)) if frame_3d_values else float("nan")}
        frame_rows.append({"sync_index": sync_index, "reference_valid_hands": int(np.count_nonzero(np.any(reference_valid[frame], axis=1))), "wilor_2d_hands": int(sum(value is not None and value.shape == (21, 2) for value in pred_by_side.values())), "fusion_3d_hands": int(sum(value is not None and value.shape == (21, 3) for value in fusion_by_side.values())), "median_2d_px": frame_errors[sync_index]["2d"], "median_3d_mm": frame_errors[sync_index]["3d"], "median_root_relative_mm": float(np.median(frame_root_values)) if frame_root_values else float("nan"), "rigid_aligned_mm": float(np.median(frame_aligned_values)) if frame_aligned_values else float("nan"), "median_angle_error_deg": float(np.median(frame_angle_values)) if frame_angle_values else float("nan")})
    joint_summary: dict[str, dict[str, Any]] = {}
    for joint in JOINT_NAMES:
        values_2d = [float(r["error_2d_px"]) for r in joint_rows if r.get("joint_name") == joint and "error_2d_px" in r]
        values_3d = [float(r["error_3d_mm"]) for r in joint_rows if r.get("joint_name") == joint and "error_3d_mm" in r]
        joint_summary[joint] = {"2d": _summary(values_2d, "px"), "3d": _summary(values_3d, "mm")}
    angle_summary = {name: _summary(values, "deg") for name, values in angle_error_values.items()}
    files = {"per_frame_errors": "per_frame_errors.csv", "per_joint_errors": "per_joint_errors.csv", "per_finger_angles": "per_finger_angles.csv"}
    if args.render_video:
        files["video"] = _render_video(output, dataset, manifest, rows, camera, reference_pixels, reference_pixel_valid, prediction_rows, frame_errors)
    _write_csv(output / files["per_frame_errors"], frame_rows, list(frame_rows[0]) if frame_rows else ["sync_index"])
    _write_csv(output / files["per_joint_errors"], joint_rows, ["sync_index", "side", "joint_index", "joint_name", "error_2d_px", "error_3d_mm"])
    _write_csv(output / files["per_finger_angles"], angle_rows, ["sync_index", "side", "angle_name", "nokov_deg", "wilor_deg", "absolute_error_deg"])
    fusion_summary = json.loads((args.fusion.parent / "summary.json").read_text(encoding="utf-8")) if args.fusion and (args.fusion.parent / "summary.json").exists() else None
    fusion_assessment = None
    if fusion_summary is not None:
        mode = fusion_summary.get("parameters", {}).get("detector_handedness", "strict")
        raw_mismatch = int(fusion_summary.get("raw_detector_handedness_mismatch_observation_count", fusion_summary.get("detector_handedness_mismatch_observation_count", 0)))
        association_violations = int(fusion_summary.get("association_handedness_violation_count", raw_mismatch))
        accepted_rate = float(fusion_summary.get("accepted_rate", 0.0))
        identity_ok = association_violations == 0 if mode == "repair" else raw_mismatch == 0
        formal = (
            args.fusion_identity_mode == "reported"
            and identity_ok
            and accepted_rate >= 0.5
        )
        fusion_assessment = {
            "status": "formal_candidate" if formal else "diagnostic_only",
            "reason": (
                "geometry-repaired identity is internally consistent and coverage is adequate"
                if mode == "repair" and formal else
                "strict detector handedness and adequate accepted-frame coverage"
                if formal else
                f"fusion_identity_mode={args.fusion_identity_mode} is diagnostic-only"
                if args.fusion_identity_mode != "reported" else
                f"raw_detector_mismatch={raw_mismatch}, association_violations={association_violations}, accepted_rate={accepted_rate:.3f}"
            ),
        }
    report = {
        "schema": "nokov_wilor_evaluation_v1",
        "status": "ok",
        "reference": {
            "source": "NOKOV physical marker reference",
            "mapping": {
                "left": "WristM + physical Thumb[4,8,6,7] + Index[9,10,11,5] + remaining named chains",
                "right": "WristM + Finger{Thumb,Index,Middle,Ring,Pinky}1..4 (original)",
            },
            "joint_order": list(JOINT_NAMES),
            "marker_index_by_side_joint": {
                side: MARKER_INDEX_BY_SIDE_JOINT[index].tolist()
                for index, side in enumerate(SIDES)
            },
            "marker_name_by_joint": list(MARKER_NAME_BY_JOINT),
            "coordinate_frame": "GEN raw IMU/base",
            "time_correction_s": float(calibration["time"].get("selected_correction_s", 0.0)),
        },
        "inputs": {"session": str(session), "camera": args.camera, "predictions": str(args.predictions.resolve()), "fusion": str(args.fusion.resolve()) if args.fusion else None, "fusion_identity_mode": args.fusion_identity_mode, "frame_count": len(rows), "valid_reference_frames": valid_reference_frames, "wilor_2d_hand_observations": prediction_hand_count, "fusion_3d_hand_observations": fusion_hand_count, "ignored_pre_overlap_frames": int(len(rows) - valid_reference_frames)},
        "metrics": {
            "wilor_2d_reprojection_px": _summary(pixel_errors, "px"),
            "fusion_3d_absolute_mm": _summary(abs_errors, "mm"),
            "per_side": {
                side: {
                    "wilor_2d_reprojection_px": _summary(pixel_errors_by_side[side], "px"),
                    "fusion_3d_absolute_mm": _summary(abs_errors_by_side[side], "mm"),
                }
                for side in SIDES
            },
            "fusion_3d_root_relative_mm": _summary(root_errors, "mm"),
            "fusion_3d_rigid_aligned_mm": _summary(aligned_errors, "mm"),
            "finger_bend_angle_absolute_error_deg": angle_summary,
            "per_joint": joint_summary,
        },
        "fusion_source_summary": fusion_summary,
        "fusion_assessment": fusion_assessment,
        "files": files,
        "quality_filter": {
            "minimum_fusion_inlier_views_per_joint": 2,
            "max_fusion_joint_radius_from_wrist_m": args.max_fusion_hand_radius_m,
        },
        "warning": "The reference uses physical marker balls as optical joint proxies; their centers are not exact anatomical joint centers. Fusion joints beyond the reported hand-radius gate are excluded as low-parallax depth outliers. Oracle identity mode uses NOKOV only for diagnosis and is not a formal evaluation.",
    }
    report_path = output / "metrics.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"status": report["status"], "wilor_2d": report["metrics"]["wilor_2d_reprojection_px"], "fusion_3d": report["metrics"]["fusion_3d_absolute_mm"], "root_relative_3d": report["metrics"]["fusion_3d_root_relative_mm"], "angle": {name: value for name, value in angle_summary.items()}, "report": str(report_path), "files": files}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
