#!/usr/bin/env python3
"""Refine NOKOV head-to-camera extrinsics from many visible glove marker balls.

This is a session calibration: it detects the physical reflective balls in raw
camera images, associates them with synchronized NOKOV Hand(24) points, fits one
constant T_camera_head_rigidbody on training frames, and reports errors on
held-out frames.  It intentionally does not use WiLoR anatomical hand centres.
"""

from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy.optimize import least_squares, linear_sum_assignment
from scipy.spatial.transform import Rotation

from diagnose_nokov_coordinate_chain import inverse
from refine_nokov_marker_camera_alignment import (
    correction_matrix,
    draw_marker_points,
)
from render_nokov_wilor_camera_alignment import (
    interpolate_markers,
    load_marker_tracks,
    project_double_sphere,
    read_csv,
    transform_points,
)
from synchronize_ego_imu_nokov import interpolate_rigid_poses, read_nokov_poses


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True, type=Path)
    parser.add_argument("--dataset", required=True, type=Path)
    parser.add_argument("--hand-eye-json", required=True, type=Path)
    parser.add_argument("--camera", default="camera2")
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--frame-stride", type=int, default=3)
    parser.add_argument(
        "--validation-modulo",
        type=int,
        default=5,
        help=(
            "frame split period: phase 0 is final held-out validation, phase 1 "
            "selects the time correction, and phases 2..N-1 fit the transform"
        ),
    )
    parser.add_argument("--blob-threshold", type=int, default=160)
    parser.add_argument("--search-margin-px", type=float, default=100.0)
    parser.add_argument("--initial-match-gate-px", type=float, default=18.0)
    parser.add_argument("--final-match-gate-px", type=float, default=15.0)
    parser.add_argument("--max-frame-shift-px", type=float, default=100.0)
    parser.add_argument("--max-time-correction-s", type=float, default=0.04)
    parser.add_argument("--time-step-s", type=float, default=0.005)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--preview-count", type=int, default=8)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--render-video", action="store_true")
    return parser.parse_args()


def canonical_ego_to_raw_imu() -> np.ndarray:
    """T_I_E: official EGO local (X forward,Y left,Z up) -> raw IMU/GEN base."""
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = np.asarray(
        [[0.0, 1.0, 0.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]],
        dtype=np.float64,
    )
    return result


def initial_camera_from_body(
    camera: dict[str, Any], calibration: dict[str, Any]
) -> np.ndarray:
    t_b_e = np.asarray(calibration["transforms"]["T_B_E"]["matrix"], dtype=np.float64)
    return inverse(np.asarray(camera["T_base_camera"], dtype=np.float64)) @ canonical_ego_to_raw_imu() @ inverse(t_b_e)


def contrast_blob_centers(
    image: np.ndarray,
    predicted: np.ndarray,
    threshold: int,
    margin_px: float,
) -> np.ndarray:
    """Detect compact bright blobs surrounded by the dark glove material."""
    finite = np.isfinite(predicted).all(axis=1)
    if not np.any(finite):
        return np.empty((0, 2), dtype=np.float64)
    height, width = image.shape[:2]
    minimum = np.min(predicted[finite], axis=0) - margin_px
    maximum = np.max(predicted[finite], axis=0) + margin_px
    x_min = max(0, int(math.floor(minimum[0])))
    y_min = max(0, int(math.floor(minimum[1])))
    x_max = min(width, int(math.ceil(maximum[0])))
    y_max = min(height, int(math.ceil(maximum[1])))

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    mask = ((hsv[:, :, 1] < 110) & (hsv[:, :, 2] > threshold)).astype(np.uint8)
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
    output: list[np.ndarray] = []
    for component in range(1, count):
        x, y, blob_width, blob_height, area = stats[component]
        aspect = max(blob_width, blob_height) / max(1, min(blob_width, blob_height))
        center = centers[component]
        if not (
            3 <= area <= 180
            and 2 <= blob_width <= 28
            and 2 <= blob_height <= 28
            and aspect <= 3.0
            and x_min <= center[0] <= x_max
            and y_min <= center[1] <= y_max
        ):
            continue
        pad = 7
        xa, ya = max(0, x - pad), max(0, y - pad)
        xb = min(width, x + blob_width + pad)
        yb = min(height, y + blob_height + pad)
        component_patch = labels[ya:yb, xa:xb] == component
        expanded = cv2.dilate(component_patch.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        annulus = ~expanded
        if not np.any(component_patch) or not np.any(annulus):
            continue
        center_value = float(np.mean(gray[ya:yb, xa:xb][component_patch]))
        surround_value = float(np.median(gray[ya:yb, xa:xb][annulus]))
        if surround_value > 145.0 or center_value - surround_value < 55.0:
            continue
        output.append(center)
    if not output:
        return np.empty((0, 2), dtype=np.float64)
    return np.asarray(output, dtype=np.float64)


def _hungarian_pairs(
    shifted: np.ndarray, components: np.ndarray, gate_px: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    distances = np.linalg.norm(
        shifted[:, None, :] - components[None, :, :], axis=2
    )
    dummy = np.full((len(shifted), len(shifted)), gate_px, dtype=np.float64)
    rows, columns = linear_sum_assignment(np.hstack([distances, dummy]))
    use = columns < len(components)
    rows, columns = rows[use], columns[use]
    use = distances[rows, columns] <= gate_px
    rows, columns = rows[use], columns[use]
    return rows, columns, distances[rows, columns]


def associate_with_shift_vote(
    predicted: np.ndarray,
    components: np.ndarray,
    gate_px: float,
    max_shift_px: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Find a one-to-one association after a robust per-frame 2-D shift vote."""
    if len(predicted) == 0 or len(components) == 0:
        return (
            np.empty(0, dtype=int), np.empty(0, dtype=int),
            np.empty(0, dtype=np.float64), np.zeros(2, dtype=np.float64),
        )
    differences = components[None, :, :] - predicted[:, None, :]
    flat = differences.reshape(-1, 2)
    flat = flat[np.linalg.norm(flat, axis=1) <= max_shift_px]
    if len(flat) == 0:
        return (
            np.empty(0, dtype=int), np.empty(0, dtype=int),
            np.empty(0, dtype=np.float64), np.zeros(2, dtype=np.float64),
        )
    bin_size = max(3.0, gate_px * 0.35)
    bins = np.rint(flat / bin_size).astype(np.int32)
    counts = Counter(map(tuple, bins.tolist()))
    candidates = [np.zeros(2, dtype=np.float64)]
    for key, _count in counts.most_common(40):
        key_array = np.asarray(key, dtype=np.int32)
        local = flat[np.all(np.abs(bins - key_array) <= 1, axis=1)]
        if len(local):
            candidates.append(np.median(local, axis=0))

    best: tuple[tuple[int, float, float], np.ndarray, np.ndarray, np.ndarray, np.ndarray] | None = None
    for shift in candidates:
        rows, columns, distances = _hungarian_pairs(
            predicted + shift, components, gate_px
        )
        score = (
            int(len(rows)),
            -float(np.median(distances)) if len(distances) else -float("inf"),
            -float(np.linalg.norm(shift)),
        )
        candidate = (score, rows, columns, distances, shift)
        if best is None or candidate[0] > best[0]:
            best = candidate
    assert best is not None
    return best[1], best[2], best[3], best[4]


def flatten_projection(
    pixels: np.ndarray, valid: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    indices = np.argwhere(valid & np.isfinite(pixels).all(axis=2))
    return indices, pixels[indices[:, 0], indices[:, 1]]


def body_points_at_times(
    target_s: np.ndarray,
    rigid_time_s: np.ndarray,
    rigid_frames: np.ndarray,
    rigid_position: np.ndarray,
    rigid_quaternion: np.ndarray,
    marker_time_s: np.ndarray,
    marker_points: np.ndarray,
    marker_valid: np.ndarray,
    max_gap_s: float,
) -> tuple[np.ndarray, np.ndarray, dict[str, np.ndarray]]:
    rigid = interpolate_rigid_poses(
        rigid_time_s, rigid_frames, rigid_position, rigid_quaternion,
        target_s, max_gap_s,
    )
    world_points, world_valid, _ = interpolate_markers(
        marker_time_s, marker_points, marker_valid, target_s, max_gap_s
    )
    body_points = np.full_like(world_points, np.nan, dtype=np.float64)
    body_valid = world_valid.copy()
    for frame in range(len(target_s)):
        if not rigid["valid"][frame]:
            body_valid[frame] = False
            continue
        world_to_body = inverse(
            _head_pose(rigid["position_mm"][frame], rigid["quaternion_xyzw"][frame])
        )
        for side in (0, 1):
            use = body_valid[frame, side]
            if np.any(use):
                body_points[frame, side, use] = transform_points(
                    world_to_body, world_points[frame, side, use] * 0.001
                )
    return body_points, body_valid, rigid


def _head_pose(position_mm: np.ndarray, quaternion_xyzw: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = Rotation.from_quat(quaternion_xyzw).as_matrix()
    result[:3, 3] = position_mm * 0.001
    return result


def project_body_points(
    camera: dict[str, Any], transform_camera_body: np.ndarray,
    points: np.ndarray, valid: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    pixels = np.full((2, 24, 2), np.nan, dtype=np.float64)
    projected_valid = np.zeros((2, 24), dtype=bool)
    for side in (0, 1):
        use = valid[side]
        if not np.any(use):
            continue
        camera_points = transform_points(transform_camera_body, points[side, use])
        values, inside = project_double_sphere(camera, camera_points)
        selected = np.flatnonzero(use)
        pixels[side, selected[inside]] = values[inside]
        projected_valid[side, selected[inside]] = True
    return pixels, projected_valid


def fit_transform(
    camera: dict[str, Any], base: np.ndarray,
    body_points: np.ndarray, body_valid: np.ndarray,
    records: list[dict[str, Any]],
) -> tuple[np.ndarray, dict[str, Any]]:
    points = np.asarray(
        [body_points[r["frame"], r["side"], r["marker"]] for r in records],
        dtype=np.float64,
    )
    observations = np.asarray([r["pixel"] for r in records], dtype=np.float64)

    def residual(parameters: np.ndarray) -> np.ndarray:
        transformed = transform_points(correction_matrix(parameters) @ base, points)
        pixels, valid = project_double_sphere(camera, transformed)
        values = pixels - observations
        values[~valid] = 500.0
        return values.reshape(-1)

    lower = np.asarray([-0.45, -0.45, -0.45, -0.20, -0.20, -0.20])
    upper = -lower
    solution = least_squares(
        residual, np.zeros(6), bounds=(lower, upper),
        loss="soft_l1", f_scale=3.0, max_nfev=500,
    )
    transform = correction_matrix(solution.x) @ base
    errors = np.linalg.norm(residual(solution.x).reshape(-1, 2), axis=1)
    return transform, {
        "record_count": len(records),
        "median_px": float(np.median(errors)),
        "p95_px": float(np.percentile(errors, 95)),
        "rms_px": float(np.sqrt(np.mean(errors**2))),
        "correction_rotation_deg": float(np.linalg.norm(solution.x[:3]) * 180.0 / np.pi),
        "correction_translation_mm": (solution.x[3:] * 1000.0).tolist(),
    }


def record_errors(
    camera: dict[str, Any], transform_camera_body: np.ndarray,
    body_points: np.ndarray, records: list[dict[str, Any]],
) -> np.ndarray:
    if not records:
        return np.empty(0, dtype=np.float64)
    points = np.asarray(
        [body_points[r["frame"], r["side"], r["marker"]] for r in records]
    )
    observations = np.asarray([r["pixel"] for r in records])
    pixels, valid = project_double_sphere(
        camera, transform_points(transform_camera_body, points)
    )
    errors = np.linalg.norm(pixels - observations, axis=1)
    errors[~valid] = 500.0
    return errors


def error_summary(errors: np.ndarray) -> dict[str, Any]:
    if len(errors) == 0:
        return {"count": 0, "median_px": None, "p95_px": None, "within_10px_ratio": None}
    return {
        "count": int(len(errors)),
        "median_px": float(np.median(errors)),
        "p95_px": float(np.percentile(errors, 95)),
        "rms_px": float(np.sqrt(np.mean(errors**2))),
        "within_5px_ratio": float(np.mean(errors <= 5.0)),
        "within_10px_ratio": float(np.mean(errors <= 10.0)),
        "within_15px_ratio": float(np.mean(errors <= 15.0)),
    }


def association_summary(reports: list[dict[str, Any]]) -> dict[str, Any]:
    projected = sum(report["projected_count"] for report in reports)
    detected = sum(report["blob_count"] for report in reports)
    matched = sum(report["matched_count"] for report in reports)
    opportunities = sum(
        min(report["projected_count"], report["blob_count"])
        for report in reports
    )
    return {
        "sampled_frame_count": len(reports),
        "frames_with_at_least_8_matches": sum(
            report["matched_count"] >= 8 for report in reports
        ),
        "projected_point_count_including_occluded": projected,
        "detected_bright_blob_count": detected,
        "associated_point_count": matched,
        "associated_over_detected_ratio": (
            float(matched / detected) if detected else None
        ),
        "associated_over_projected_ratio_including_occluded": (
            float(matched / projected) if projected else None
        ),
        "associated_over_per_frame_minimum_ratio": (
            float(matched / opportunities) if opportunities else None
        ),
    }


def collect_records(
    frames: list[np.ndarray], camera: dict[str, Any],
    transform_camera_body: np.ndarray,
    body_points: np.ndarray, body_valid: np.ndarray,
    frame_indices: list[int], threshold: int, margin_px: float,
    gate_px: float, max_shift_px: float,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    records: list[dict[str, Any]] = []
    frame_reports: list[dict[str, Any]] = []
    for frame in frame_indices:
        pixels, projected_valid = project_body_points(
            camera, transform_camera_body, body_points[frame], body_valid[frame]
        )
        source_indices, predicted = flatten_projection(pixels, projected_valid)
        blobs = contrast_blob_centers(frames[frame], predicted, threshold, margin_px)
        rows, columns, distances, shift = associate_with_shift_vote(
            predicted, blobs, gate_px, max_shift_px
        )
        frame_reports.append({
            "frame": frame,
            "projected_count": int(len(predicted)),
            "blob_count": int(len(blobs)),
            "matched_count": int(len(rows)),
            "association_median_px_after_shift": (
                float(np.median(distances)) if len(distances) else None
            ),
            "association_shift_px": shift.tolist(),
        })
        if len(rows) < 8:
            continue
        for row, column in zip(rows, columns):
            side, marker = source_indices[row]
            records.append({
                "frame": int(frame), "side": int(side), "marker": int(marker),
                "pixel": blobs[column].tolist(),
            })
    return records, frame_reports


def read_video(path: Path, count: int) -> list[np.ndarray]:
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise RuntimeError(f"cannot open {path}")
    frames = []
    try:
        while len(frames) < count:
            ok, frame = capture.read()
            if not ok:
                break
            frames.append(frame)
    finally:
        capture.release()
    if len(frames) != count:
        raise RuntimeError(f"decoded {len(frames)} frames, expected {count}")
    return frames


def render_result(
    output: Path, frames: list[np.ndarray], rows: list[dict[str, str]],
    camera: dict[str, Any], initial: np.ndarray, final: np.ndarray,
    body_points: np.ndarray, body_valid: np.ndarray,
    preview_count: int, render_video: bool, time_correction_s: float,
) -> dict[str, Any]:
    width, height = camera["image_size"]
    timestamps = np.asarray([int(row[f"{camera['camera_id']}_timestamp_ns"]) for row in rows])
    deltas = np.diff(timestamps).astype(np.float64) * 1e-9
    fps = float(1.0 / np.median(deltas[deltas > 0]))
    video_path = output / f"{camera['camera_id']}_nokov_hand24_multiframe_aligned.mp4"
    comparison_path = output / f"{camera['camera_id']}_before_after_multiframe.mp4"
    writers: list[cv2.VideoWriter] = []
    if render_video:
        writers = [
            cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height)),
            cv2.VideoWriter(str(comparison_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width * 2, height)),
        ]
        if not all(writer.isOpened() for writer in writers):
            for writer in writers:
                writer.release()
            raise RuntimeError("cannot create output video")
    valid_frame_indices = np.flatnonzero(np.any(body_valid, axis=(1, 2)))
    preview_indices = set(
        np.linspace(
            int(valid_frame_indices[0]),
            int(valid_frame_indices[-1]),
            min(preview_count, len(valid_frame_indices)),
            dtype=int,
        ).tolist()
    ) if preview_count > 0 and len(valid_frame_indices) else set()
    preview_rows = []
    for index, frame in enumerate(frames):
        before_px, before_ok = project_body_points(camera, initial, body_points[index], body_valid[index])
        after_px, after_ok = project_body_points(camera, final, body_points[index], body_valid[index])
        before = frame.copy()
        after = frame.copy()
        draw_marker_points(before, before_px, before_ok)
        draw_marker_points(after, after_px, after_ok)
        cv2.rectangle(before, (0, 0), (width, 48), (10, 12, 18), -1)
        cv2.rectangle(after, (0, 0), (width, 48), (10, 12, 18), -1)
        cv2.putText(before, "BEFORE: canonical EGO-to-raw-IMU chain", (14, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (245,245,245), 2, cv2.LINE_AA)
        cv2.putText(after, f"MULTIFRAME T_camera_head | dt={time_correction_s:+.3f}s | held-out validated", (14, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (245,245,245), 2, cv2.LINE_AA)
        if not np.any(after_ok):
            cv2.putText(
                after, "NO SYNCHRONIZED NOKOV DATA", (14, 82),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (30, 90, 255), 2, cv2.LINE_AA,
            )
        if not np.any(before_ok):
            cv2.putText(
                before, "NO SYNCHRONIZED NOKOV DATA", (14, 82),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (30, 90, 255), 2, cv2.LINE_AA,
            )
        if render_video:
            writers[0].write(after)
            writers[1].write(np.hstack([before, after]))
        if index in preview_indices:
            preview_rows.append(cv2.resize(after, (800, 650), interpolation=cv2.INTER_AREA))
    for writer in writers:
        writer.release()
    contact_path = output / "multiframe_alignment_contact_sheet.jpg"
    if preview_rows:
        cv2.imwrite(str(contact_path), np.vstack(preview_rows))
    return {
        "video": video_path.name if render_video else None,
        "before_after_video": comparison_path.name if render_video else None,
        "contact_sheet": contact_path.name if preview_rows else None,
        "fps": fps,
        "frame_count": len(frames),
        "frames_with_synchronized_nokov_points": int(len(valid_frame_indices)),
        "first_frame_with_synchronized_nokov_points": (
            int(valid_frame_indices[0]) if len(valid_frame_indices) else None
        ),
        "last_frame_with_synchronized_nokov_points": (
            int(valid_frame_indices[-1]) if len(valid_frame_indices) else None
        ),
    }


def main() -> int:
    args = parse_args()
    if (
        args.frame_stride < 1 or args.validation_modulo < 3
        or args.time_step_s <= 0 or args.max_time_correction_s < 0
        or not 0 <= args.blob_threshold <= 255
    ):
        raise ValueError("invalid stride, validation split, time grid or blob threshold")
    session = args.session_dir.resolve()
    dataset = args.dataset.resolve()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)

    manifest = json.loads((dataset / "manifest.json").read_text(encoding="utf-8"))
    if args.camera not in manifest["camera_ids"]:
        raise ValueError(f"camera {args.camera!r} is not in the dataset")
    camera = json.loads((dataset / "calibration" / f"{args.camera}.json").read_text(encoding="utf-8"))
    rows = read_csv(dataset / "multiview_frames.csv")[: args.max_frames or None]
    video_path = dataset / "cameras" / args.camera / manifest["storage"]["video_filename"]
    frames = read_video(video_path, len(rows))

    sync = json.loads((session / "synchronization" / "imu_nokov_sync.json").read_text(encoding="utf-8"))["time_mapping"]
    image_timestamps = np.asarray([int(row[f"{args.camera}_timestamp_ns"]) for row in rows])
    target_s = (
        float(sync["a"]) * (image_timestamps - int(sync["ego_origin_timestamp_ns"])).astype(np.float64) * 1e-9
        + float(sync["b_s"])
    )
    origin_raw = int(sync["nokov_origin_timestamp_raw"])
    scale = float(sync["nokov_seconds_per_timestamp_unit"])
    rigid_ts, rigid_frames, rigid_position, rigid_quaternion = read_nokov_poses(
        session / "nokov" / "nokov_rigid_bodies.csv", "head_rigidbody", "device_timestamp_raw"
    )
    marker_ts, marker_points, marker_valid, marker_names = load_marker_tracks(
        session / "nokov" / "nokov_markers.csv"
    )
    rigid_time_s = (rigid_ts - origin_raw).astype(np.float64) * scale
    marker_time_s = (marker_ts - origin_raw).astype(np.float64) * scale
    calibration = json.loads(args.hand_eye_json.read_text(encoding="utf-8"))
    initial = initial_camera_from_body(camera, calibration)

    base_points, base_valid, _rigid = body_points_at_times(
        target_s, rigid_time_s, rigid_frames, rigid_position, rigid_quaternion,
        marker_time_s, marker_points, marker_valid, args.max_interpolation_gap_s,
    )
    candidate_frames = [
        index for index in range(0, len(rows), args.frame_stride)
        if np.count_nonzero(base_valid[index]) >= 20
    ]
    seed_records, seed_reports = collect_records(
        frames, camera, initial, base_points, base_valid, candidate_frames,
        args.blob_threshold, args.search_margin_px,
        args.initial_match_gate_px, args.max_frame_shift_px,
    )
    def split_phase(record: dict[str, Any]) -> int:
        return (record["frame"] // args.frame_stride) % args.validation_modulo

    # Keep both the time-selection frames and the final held-out frames out of
    # this preliminary image-driven fit.  They may be associated later, but
    # their pixels cannot influence the preliminary transform.
    train_seed = [r for r in seed_records if split_phase(r) >= 2]
    if len(train_seed) < 60:
        raise RuntimeError(f"only {len(train_seed)} training correspondences; need at least 60")
    first_fit, first_quality = fit_transform(camera, initial, base_points, base_valid, train_seed)

    # Re-associate around the first multi-frame fit; per-frame shifts are now
    # tightly bounded and are used only to determine identities, never in the fit residual.
    refined_records, refined_reports = collect_records(
        frames, camera, first_fit, base_points, base_valid, candidate_frames,
        args.blob_threshold, max(55.0, args.search_margin_px * 0.65),
        args.final_match_gate_px, min(30.0, args.max_frame_shift_px),
    )
    fit_records = [r for r in refined_records if split_phase(r) >= 2]
    time_selection_records = [r for r in refined_records if split_phase(r) == 1]
    held_out_records = [r for r in refined_records if split_phase(r) == 0]
    if (
        len(fit_records) < 60
        or len(time_selection_records) < 20
        or len(held_out_records) < 20
    ):
        raise RuntimeError(
            "insufficient refined correspondences: "
            f"fit={len(fit_records)} time-selection={len(time_selection_records)} "
            f"held-out={len(held_out_records)}"
        )

    time_candidates = np.arange(
        -args.max_time_correction_s,
        args.max_time_correction_s + args.time_step_s * 0.5,
        args.time_step_s,
    )
    time_results: list[dict[str, Any]] = []
    best: tuple[float, float, np.ndarray, np.ndarray, np.ndarray] | None = None
    for correction_s in time_candidates:
        points, valid, _ = body_points_at_times(
            target_s + correction_s,
            rigid_time_s, rigid_frames, rigid_position, rigid_quaternion,
            marker_time_s, marker_points, marker_valid,
            args.max_interpolation_gap_s,
        )
        usable_fit = [r for r in fit_records if valid[r["frame"], r["side"], r["marker"]]]
        usable_time_selection = [
            r for r in time_selection_records
            if valid[r["frame"], r["side"], r["marker"]]
        ]
        transform, quality = fit_transform(camera, first_fit, points, valid, usable_fit)
        errors = record_errors(camera, transform, points, usable_time_selection)
        score = float(np.median(errors) + 0.15 * np.percentile(errors, 90))
        time_results.append({
            "time_correction_s": float(correction_s),
            "time_selection_score": score,
            "time_selection": error_summary(errors),
            "transform_fit": quality,
        })
        candidate = (score, float(correction_s), transform, points, valid)
        if best is None or candidate[0] < best[0]:
            best = candidate
    assert best is not None
    _score, best_time, _selection_transform, final_points, final_valid = best
    final_fit_records = [
        r for r in fit_records + time_selection_records
        if final_valid[r["frame"], r["side"], r["marker"]]
    ]
    # Once time has been selected, refit the spatial transform with all
    # non-held-out observations.  Phase-0 pixels remain untouched until the
    # final metric below.
    final_transform, final_fit_quality = fit_transform(
        camera, first_fit, final_points, final_valid, final_fit_records
    )
    training_errors = record_errors(
        camera, final_transform, final_points, final_fit_records
    )
    validation_errors = record_errors(
        camera, final_transform, final_points, held_out_records
    )

    files = render_result(
        output, frames, rows, camera, initial, final_transform,
        final_points, final_valid, args.preview_count, args.render_video, best_time,
    )
    final_raw_imu_from_body = (
        np.asarray(camera["T_base_camera"], dtype=np.float64) @ final_transform
    )
    held_out_reports = [
        report for report in refined_reports
        if (report["frame"] // args.frame_stride) % args.validation_modulo == 0
    ]
    report = {
        "schema": "nokov_camera_multiframe_marker_calibration_v1",
        "status": "session_calibrated_held_out_validated",
        "camera": args.camera,
        "transform_convention": "T_camera_head_rigidbody maps head-rigidbody coordinates into camera optical coordinates",
        "time": {
            "base_mapping": sync,
            "selected_correction_s": best_time,
            "grid": time_results,
        },
        "initial": {
            "source": "T_camera_GENbase * canonical_T_rawIMU_EGO * T_EGO_head",
            "canonical_EGO_to_raw_IMU_translation_m": [0.0, 0.0, 0.0],
            "T_camera_head_rigidbody": initial.tolist(),
            "first_fit": first_quality,
        },
        "final": {
            "T_camera_head_rigidbody": final_transform.tolist(),
            "quaternion_xyzw": Rotation.from_matrix(final_transform[:3, :3]).as_quat().tolist(),
            "translation_m": final_transform[:3, 3].tolist(),
            "T_raw_imu_head_rigidbody": final_raw_imu_from_body.tolist(),
            "raw_imu_transform_note": (
                "For another GEN camera k, use "
                "T_camera_k_head = inverse(T_raw_imu_camera_k) * "
                "T_raw_imu_head_rigidbody. camera_info.T_base_camera is "
                "T_raw_imu_camera_k in this dataset."
            ),
        },
        "correspondences": {
            "sampled_frame_count": len(candidate_frames),
            "seed_record_count": len(seed_records),
            "refined_record_count": len(refined_records),
            "transform_fit_record_count": len(fit_records),
            "time_selection_record_count": len(time_selection_records),
            "final_fit_record_count": len(final_fit_records),
            "held_out_record_count": len(held_out_records),
            "seed_frames": seed_reports,
            "refined_frames": refined_reports,
            "marker_names": marker_names,
            "all_sampled_association_coverage": association_summary(refined_reports),
            "held_out_association_coverage": association_summary(held_out_reports),
        },
        "quality": {
            "final_fit_reprojection": error_summary(training_errors),
            "final_fit_optimizer": final_fit_quality,
            "held_out_reprojection": error_summary(validation_errors),
        },
        "files": files,
        "warning": (
            "This transform is calibrated from the same session's visible physical marker balls. "
            "Held-out frames test temporal generalization, but an independent session is still "
            "required before treating it as reusable production ground truth."
        ),
    }
    report_path = output / "T_camera_head_rigidbody_multiframe.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "status": report["status"],
        "selected_time_correction_s": best_time,
        "final_fit": report["quality"]["final_fit_reprojection"],
        "held_out": report["quality"]["held_out_reprojection"],
        "files": files,
        "report": str(report_path),
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
