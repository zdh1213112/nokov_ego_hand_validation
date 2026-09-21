#!/usr/bin/env python3
"""Detect, marker-resolve, and gap-fill NOKOV rigid-body poses.

The raw capture is never modified.  Two CSVs are written:

* nokov_rigid_bodies_cleaned.csv: trusted SDK or independently marker-resolved poses.
* nokov_rigid_bodies_filled.csv: the cleaned stream plus short-gap interpolation.

PICO data is deliberately not read: the evaluated device must not repair its truth source.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from itertools import permutations
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import slerp_quaternions, write_json


POSE_FIELDS = ("x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw")
EXTRA_FIELDS = (
    "cleaning_status", "raw_valid_numeric", "marker_count",
    "raw_marker_rms_mm", "cleaned_marker_rms_mm", "fill_gap_s", "confidence",
)


@dataclass
class Pose:
    position_mm: np.ndarray
    rotation: Rotation


@dataclass
class Candidate:
    pose: Pose
    rms_mm: float
    assignment: tuple[int, ...]
    direct_ids: bool


@dataclass
class Frame:
    row: dict[str, str]
    frame_no: int
    timestamp: int
    raw_pose: Pose | None
    markers: list[tuple[int, np.ndarray]]
    pose: Pose | None = None
    status: str = "invalid"
    raw_rms_mm: float = float("nan")
    cleaned_rms_mm: float = float("nan")
    fill_gap_s: float = float("nan")
    confidence: str = "none"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--rigid-body", action="append")
    parser.add_argument("--minimum-marker-count", type=int, default=3)
    parser.add_argument("--minimum-marker-gate-mm", type=float, default=1.0)
    parser.add_argument("--marker-gate-mad-scale", type=float, default=8.0)
    parser.add_argument("--candidate-residual-margin-mm", type=float, default=0.25)
    parser.add_argument("--max-fill-gap-s", type=float, default=0.05)
    parser.add_argument("--temporal-position-scale-mm", type=float, default=10.0)
    parser.add_argument("--temporal-rotation-scale-deg", type=float, default=10.0)
    parser.add_argument("--no-plot", action="store_true")
    return parser.parse_args()


def finite_pose(row: dict[str, str]) -> Pose | None:
    if row.get("valid_numeric", "1") != "1":
        return None
    try:
        values = np.asarray([float(row[key]) for key in POSE_FIELDS], dtype=np.float64)
    except (KeyError, TypeError, ValueError):
        return None
    if not np.isfinite(values).all():
        return None
    norm = float(np.linalg.norm(values[3:]))
    if norm < 1e-12:
        return None
    return Pose(values[:3], Rotation.from_quat(values[3:] / norm))


def load_frames(
    body_csv: Path, marker_csv: Path, selected: set[str] | None,
) -> tuple[list[str], dict[str, list[Frame]]]:
    marker_rows: dict[tuple[str, int], list[tuple[int, np.ndarray]]] = {}
    with marker_csv.open("r", encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            name = row.get("rigid_body_name", "")
            if selected and name not in selected or row.get("valid", "1") != "1":
                continue
            try:
                key = (name, int(row["frame_no"]))
                marker = (
                    int(row["marker_id"]),
                    np.asarray([float(row[k]) for k in ("x_mm", "y_mm", "z_mm")]),
                )
            except (KeyError, TypeError, ValueError):
                continue
            if np.isfinite(marker[1]).all():
                marker_rows.setdefault(key, []).append(marker)
    grouped: dict[str, list[Frame]] = {}
    with body_csv.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        fields = list(reader.fieldnames or [])
        for row in reader:
            name = row.get("rigid_body_name", "")
            if selected and name not in selected:
                continue
            try:
                number, timestamp = int(row["frame_no"]), int(float(row["device_timestamp_raw"]))
            except (KeyError, TypeError, ValueError):
                continue
            grouped.setdefault(name, []).append(Frame(
                row=dict(row), frame_no=number, timestamp=timestamp,
                raw_pose=finite_pose(row), markers=marker_rows.get((name, number), []),
            ))
    for frames in grouped.values():
        frames.sort(key=lambda item: (item.timestamp, item.frame_no))
    return fields, grouped


def build_template(frames: list[Frame], minimum_count: int) -> dict[int, np.ndarray]:
    samples: dict[int, list[np.ndarray]] = {}
    for frame in frames:
        if frame.raw_pose is None or len(frame.markers) < minimum_count:
            continue
        inverse = frame.raw_pose.rotation.inv()
        for marker_id, world in frame.markers:
            samples.setdefault(marker_id, []).append(
                inverse.apply(world - frame.raw_pose.position_mm)
            )
    template = {
        marker_id: np.median(np.asarray(values), axis=0)
        for marker_id, values in samples.items() if len(values) >= 10
    }
    if len(template) < minimum_count:
        raise RuntimeError(
            f"only {len(template)} marker IDs have enough samples; need {minimum_count}"
        )
    return template


def pose_marker_rms(
    pose: Pose, markers: list[tuple[int, np.ndarray]], template: dict[int, np.ndarray],
) -> float:
    errors = []
    for marker_id, world in markers:
        if marker_id in template:
            predicted = pose.rotation.apply(template[marker_id]) + pose.position_mm
            errors.append(float(np.linalg.norm(world - predicted)))
    return float(np.sqrt(np.mean(np.square(errors)))) if errors else float("nan")


def kabsch(body: np.ndarray, world: np.ndarray) -> tuple[Pose, float] | None:
    if len(body) < 3:
        return None
    body_center = np.mean(body, axis=0)
    world_center = np.mean(world, axis=0)
    body_zero = body - body_center
    world_zero = world - world_center
    if np.linalg.matrix_rank(body_zero, tol=1e-6) < 2:
        return None
    u, _singular, vt = np.linalg.svd(body_zero.T @ world_zero)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    translation = world_center - rotation @ body_center
    residual = world - (body @ rotation.T + translation)
    return Pose(translation, Rotation.from_matrix(rotation)), float(
        np.sqrt(np.mean(np.sum(residual * residual, axis=1)))
    )


def marker_candidates(
    markers: list[tuple[int, np.ndarray]], template: dict[int, np.ndarray], minimum_count: int,
) -> list[Candidate]:
    # Duplicate IDs cannot define a labeled correspondence.  World points remain usable.
    unique: dict[int, np.ndarray] = {}
    for marker_id, world in markers:
        unique.setdefault(marker_id, world)
    observed = list(unique.items())
    if len(observed) < minimum_count:
        return []
    # Four-marker Tracker bodies make exhaustive assignment small (4! = 24).
    # For larger bodies keep the SDK IDs and let RANSAC-like subsets reject outliers.
    ids = sorted(template)
    candidates: list[Candidate] = []
    world = np.asarray([value for _marker_id, value in observed])
    direct = tuple(marker_id for marker_id, _value in observed)
    assignments: list[tuple[int, ...]] = []
    if all(marker_id in template for marker_id in direct):
        assignments.append(direct)
    if len(ids) <= 5 and len(observed) <= len(ids):
        assignments.extend(permutations(ids, len(observed)))
    seen: set[tuple[int, ...]] = set()
    for assignment in assignments:
        assignment = tuple(assignment)
        if assignment in seen:
            continue
        seen.add(assignment)
        solved = kabsch(np.asarray([template[value] for value in assignment]), world)
        if solved is None:
            continue
        pose, rms = solved
        candidates.append(Candidate(pose, rms, assignment, assignment == direct))
    return candidates


def predict_pose(history: list[tuple[int, Pose]], timestamp: int) -> Pose | None:
    if not history:
        return None
    if len(history) == 1:
        return history[-1][1]
    t0, first = history[-2]
    t1, second = history[-1]
    previous_dt = (t1 - t0) * 1e-3
    future_dt = (timestamp - t1) * 1e-3
    if previous_dt <= 0 or future_dt < 0 or future_dt > 0.2:
        return second
    scale = min(future_dt / previous_dt, 3.0)
    position = second.position_mm + scale * (second.position_mm - first.position_mm)
    delta = first.rotation.inv() * second.rotation
    rotation = second.rotation * Rotation.from_rotvec(delta.as_rotvec() * scale)
    return Pose(position, rotation)


def temporal_cost(candidate: Pose, predicted: Pose | None, pos_scale: float, rot_scale: float) -> float:
    if predicted is None:
        return 0.0
    position = float(np.linalg.norm(candidate.position_mm - predicted.position_mm)) / pos_scale
    rotation = float(np.degrees((predicted.rotation.inv() * candidate.rotation).magnitude())) / rot_scale
    return position + rotation


def adaptive_gate(values: list[float], minimum: float, mad_scale: float) -> dict[str, float]:
    finite = np.asarray([value for value in values if np.isfinite(value)], dtype=np.float64)
    if len(finite) < 10:
        return {"median_mm": float("nan"), "mad_mm": float("nan"), "gate_mm": minimum}
    median = float(np.median(finite))
    mad = float(np.median(np.abs(finite - median)))
    return {
        "median_mm": median,
        "mad_mm": mad,
        "gate_mm": max(minimum, median + mad_scale * 1.4826 * mad),
    }


def clean_body(frames: list[Frame], args: argparse.Namespace) -> dict[str, Any]:
    template = build_template(frames, args.minimum_marker_count)
    raw_residuals = []
    for frame in frames:
        if frame.raw_pose is not None:
            frame.raw_rms_mm = pose_marker_rms(frame.raw_pose, frame.markers, template)
            if len(frame.markers) >= args.minimum_marker_count:
                raw_residuals.append(frame.raw_rms_mm)
    gate_report = adaptive_gate(
        raw_residuals, args.minimum_marker_gate_mm, args.marker_gate_mad_scale
    )
    gate = gate_report["gate_mm"]
    history: list[tuple[int, Pose]] = []
    for frame in frames:
        prediction = predict_pose(history, frame.timestamp)
        enough = len({marker_id for marker_id, _world in frame.markers}) >= args.minimum_marker_count
        raw_good = (
            frame.raw_pose is not None and enough
            and np.isfinite(frame.raw_rms_mm) and frame.raw_rms_mm <= gate
        )
        if raw_good:
            frame.pose = frame.raw_pose
            frame.status = "raw_ok"
            frame.cleaned_rms_mm = frame.raw_rms_mm
            frame.confidence = "high"
        else:
            candidates = marker_candidates(frame.markers, template, args.minimum_marker_count)
            if candidates:
                best_rms = min(value.rms_mm for value in candidates)
                eligible = [
                    value for value in candidates
                    if value.rms_mm <= gate
                    and value.rms_mm <= best_rms + args.candidate_residual_margin_mm
                ]
                if eligible:
                    chosen = min(eligible, key=lambda value: (
                        temporal_cost(
                            value.pose, prediction, args.temporal_position_scale_mm,
                            args.temporal_rotation_scale_deg,
                        ), not value.direct_ids, value.rms_mm,
                    ))
                    frame.pose = chosen.pose
                    frame.status = "marker_resolved"
                    frame.cleaned_rms_mm = chosen.rms_mm
                    frame.confidence = "high" if len(frame.markers) >= 4 else "medium"
            if frame.pose is None and frame.raw_pose is not None and not enough:
                # Numeric SDK poses without enough marker evidence stay available but explicit.
                # They are excluded from the high-confidence count in the report.
                innovation = temporal_cost(
                    frame.raw_pose, prediction, args.temporal_position_scale_mm,
                    args.temporal_rotation_scale_deg,
                )
                if prediction is None or innovation <= 4.0:
                    frame.pose = frame.raw_pose
                    frame.status = "raw_unverified"
                    frame.confidence = "low"
        if frame.pose is not None:
            history.append((frame.timestamp, frame.pose))
            history = history[-2:]

    status_before_fill: dict[str, int] = {}
    for frame in frames:
        status_before_fill[frame.status] = status_before_fill.get(frame.status, 0) + 1
    return {
        "template_marker_ids": sorted(template),
        "template_marker_positions_body_mm": {
            str(key): value.tolist() for key, value in template.items()
        },
        "raw_marker_residual": {
            **gate_report,
            "p95_mm": float(np.percentile(raw_residuals, 95)),
            "max_mm": float(np.max(raw_residuals)),
        },
        "status_before_fill": status_before_fill,
    }


def fill_short_gaps(frames: list[Frame], max_gap_s: float) -> list[list[int]]:
    filled_runs: list[list[int]] = []
    index = 0
    while index < len(frames):
        if frames[index].pose is not None:
            index += 1
            continue
        begin = index
        while index < len(frames) and frames[index].pose is None:
            index += 1
        end = index
        if begin == 0 or end == len(frames):
            continue
        left, right = frames[begin - 1], frames[end]
        gap_s = (right.timestamp - left.timestamp) * 1e-3
        if gap_s <= 0 or gap_s > max_gap_s:
            continue
        targets = np.asarray([frame.timestamp for frame in frames[begin:end]], dtype=np.float64)
        alpha = (targets - left.timestamp) / (right.timestamp - left.timestamp)
        quaternions = slerp_quaternions(
            np.repeat(left.pose.rotation.as_quat()[None], len(alpha), axis=0),
            np.repeat(right.pose.rotation.as_quat()[None], len(alpha), axis=0), alpha,
        )
        for local, frame in enumerate(frames[begin:end]):
            frame.pose = Pose(
                (1.0 - alpha[local]) * left.pose.position_mm
                + alpha[local] * right.pose.position_mm,
                Rotation.from_quat(quaternions[local]),
            )
            frame.status = "interpolated_short_gap"
            frame.fill_gap_s = gap_s
            frame.confidence = "low"
        filled_runs.append([begin, end, len(alpha)])
    return filled_runs


def output_row(frame: Frame, include_fill: bool) -> dict[str, Any]:
    row: dict[str, Any] = dict(frame.row)
    pose = frame.pose
    allowed = pose is not None and (include_fill or frame.status != "interpolated_short_gap")
    row["raw_valid_numeric"] = frame.row.get("valid_numeric", "")
    row["valid_numeric"] = int(allowed)
    if allowed:
        values = [*pose.position_mm.tolist(), *pose.rotation.as_quat().tolist()]
        row.update(dict(zip(POSE_FIELDS, values)))
    else:
        row.update({key: "" for key in POSE_FIELDS})
    row.update({
        "cleaning_status": frame.status,
        "marker_count": len(frame.markers),
        "raw_marker_rms_mm": frame.raw_rms_mm if np.isfinite(frame.raw_rms_mm) else "",
        "cleaned_marker_rms_mm": (
            frame.cleaned_rms_mm if np.isfinite(frame.cleaned_rms_mm) else ""
        ),
        "fill_gap_s": frame.fill_gap_s if np.isfinite(frame.fill_gap_s) else "",
        "confidence": frame.confidence,
    })
    return row


def write_csv(path: Path, fields: list[str], grouped: dict[str, list[Frame]], include_fill: bool) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = fields + [value for value in EXTRA_FIELDS if value not in fields]
    rows = [frame for frames in grouped.values() for frame in frames]
    rows.sort(key=lambda frame: (frame.timestamp, frame.frame_no, frame.row.get("rigid_body_id", "")))
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(output_row(frame, include_fill) for frame in rows)


def main() -> int:
    args = parse_args()
    if (
        args.minimum_marker_count < 3 or args.minimum_marker_count > 5
        or min(
            args.minimum_marker_gate_mm, args.marker_gate_mad_scale,
            args.candidate_residual_margin_mm, args.max_fill_gap_s,
            args.temporal_position_scale_mm, args.temporal_rotation_scale_deg,
        ) <= 0
    ):
        print("[FAIL] invalid marker, residual, temporal, or gap parameter", file=sys.stderr)
        return 2
    session = args.session_dir.resolve()
    source = session / "nokov"
    output = (args.output_dir or session / "nokov_cleaned").resolve()
    selected = set(args.rigid_body) if args.rigid_body else None
    try:
        fields, grouped = load_frames(
            source / "nokov_rigid_bodies.csv",
            source / "nokov_rigid_body_markers.csv",
            selected,
        )
        if not grouped:
            raise RuntimeError("no selected rigid-body rows")
        report: dict[str, Any] = {
            "schema": "nokov_rigid_body_pose_cleaning_v1",
            "status": "ok",
            "important": (
                "No PICO data is used. Marker-resolved poses are independent NOKOV "
                "reconstructions; filled poses are for continuity and remain labeled."
            ),
            "source": {
                "rigid_bodies": str(source / "nokov_rigid_bodies.csv"),
                "rigid_body_markers": str(source / "nokov_rigid_body_markers.csv"),
            },
            "parameters": {
                "minimum_marker_count": args.minimum_marker_count,
                "minimum_marker_gate_mm": args.minimum_marker_gate_mm,
                "marker_gate_mad_scale": args.marker_gate_mad_scale,
                "candidate_residual_margin_mm": args.candidate_residual_margin_mm,
                "max_fill_gap_s": args.max_fill_gap_s,
            },
            "rigid_bodies": {},
        }
        # Clean first, then fill in memory; the cleaned CSV excludes those filled samples.
        for name, frames in grouped.items():
            body = clean_body(frames, args)
            filled = fill_short_gaps(frames, args.max_fill_gap_s)
            counts: dict[str, int] = {}
            for frame in frames:
                counts[frame.status] = counts.get(frame.status, 0) + 1
            body.update({
                "row_count": len(frames),
                "status_after_fill": counts,
                "filled_run_count": len(filled),
                "remaining_invalid_rows": counts.get("invalid", 0),
            })
            report["rigid_bodies"][name] = body
        cleaned = output / "nokov_rigid_bodies_cleaned.csv"
        filled = output / "nokov_rigid_bodies_filled.csv"
        write_csv(cleaned, fields, grouped, include_fill=False)
        write_csv(filled, fields, grouped, include_fill=True)
        report["files"] = {
            "cleaned_observed": cleaned.name,
            "filled_for_continuity": filled.name,
            "plot": None if args.no_plot else "nokov_pose_cleaning.png",
        }
        if not args.no_plot:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            figure, axes = plt.subplots(len(grouped), 2, figsize=(15, 3.5 * len(grouped)), squeeze=False)
            for row_index, (name, frames) in enumerate(grouped.items()):
                t0 = frames[0].timestamp
                time = np.asarray([(frame.timestamp - t0) * 1e-3 for frame in frames])
                residual = np.asarray([frame.raw_rms_mm for frame in frames])
                axes[row_index, 0].plot(time, residual, linewidth=0.8)
                axes[row_index, 0].axhline(
                    report["rigid_bodies"][name]["raw_marker_residual"]["gate_mm"],
                    color="red", linestyle="--", label="adaptive gate",
                )
                axes[row_index, 0].set_title(f"{name}: raw pose marker residual")
                axes[row_index, 0].set_ylabel("RMS mm")
                axes[row_index, 0].legend()
                codes = {"raw_ok": 0, "marker_resolved": 1, "raw_unverified": 2,
                         "interpolated_short_gap": 3, "invalid": 4}
                status = np.asarray([codes[frame.status] for frame in frames])
                axes[row_index, 1].scatter(time, status, c=status, cmap="viridis", s=5)
                axes[row_index, 1].set_yticks(list(codes.values()), list(codes))
                axes[row_index, 1].set_title(f"{name}: cleaning provenance")
            for axis in axes[-1]:
                axis.set_xlabel("seconds from body stream start")
            figure.tight_layout()
            figure.savefig(output / "nokov_pose_cleaning.png", dpi=150)
            plt.close(figure)
        write_json(output / "summary.json", report)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] NOKOV pose cleaning: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"NOKOV cleaned poses: {cleaned}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
