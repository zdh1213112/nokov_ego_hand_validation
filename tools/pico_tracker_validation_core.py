#!/usr/bin/env python3
"""Shared pose, interpolation and I/O helpers for PICO/NOKOV validation.

Convention throughout this module: ``T_A_B`` maps coordinates from B into A.
Quaternions in CSV and JSON are stored as ``qx,qy,qz,qw``.
"""

from __future__ import annotations

from dataclasses import dataclass
import csv
import json
from pathlib import Path
from typing import Any

import numpy as np

try:
    from scipy.spatial.transform import Rotation
except ImportError as exc:  # pragma: no cover - environment dependent
    raise RuntimeError(
        "SciPy is required: python -m pip install -r tools/requirements-calibration.txt"
    ) from exc


PICO_RAW_TO_FLU = np.asarray(
    [[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
    dtype=np.float64,
)


@dataclass(frozen=True)
class PoseSeries:
    timestamps: np.ndarray
    positions_m: np.ndarray
    quaternions_xyzw: np.ndarray

    def __post_init__(self) -> None:
        count = len(self.timestamps)
        if self.positions_m.shape != (count, 3):
            raise ValueError("positions_m must have shape (N,3)")
        if self.quaternions_xyzw.shape != (count, 4):
            raise ValueError("quaternions_xyzw must have shape (N,4)")

    def subset(self, mask: np.ndarray) -> "PoseSeries":
        return PoseSeries(
            self.timestamps[mask], self.positions_m[mask], self.quaternions_xyzw[mask]
        )


@dataclass(frozen=True)
class AlignedPair:
    pico_timestamps_ns: np.ndarray
    pico_relative_s: np.ndarray
    nokov_target_relative_s: np.ndarray
    pico_head: np.ndarray
    pico_tracker: np.ndarray
    nokov_head_rigid: np.ndarray
    nokov_tracker_rigid: np.ndarray
    maximum_bracket_gap_s: np.ndarray


def _normalized_quaternion(values: list[float]) -> np.ndarray | None:
    quaternion = np.asarray(values, dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if not np.isfinite(quaternion).all() or not (0.5 < norm < 1.5):
        return None
    return quaternion / norm


def _sorted_unique(series: PoseSeries) -> PoseSeries:
    order = np.argsort(series.timestamps, kind="stable")
    timestamps = series.timestamps[order]
    positions = series.positions_m[order]
    quaternions = series.quaternions_xyzw[order]
    keep = np.r_[True, np.diff(timestamps) > 0]
    return PoseSeries(timestamps[keep], positions[keep], quaternions[keep])


def load_pico_pose_csv(path: Path, tracker_serial: str | None = None) -> PoseSeries:
    """Load a raw PICO headset CSV or one serial from the tracker CSV."""
    timestamp_field = "motion_timestamp_ns" if tracker_serial is not None else "head_timestamp_ns"
    rows: list[tuple[int, np.ndarray, np.ndarray]] = []
    available_serials: set[str] = set()
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {
            timestamp_field, "valid_numeric", "x_m", "y_m", "z_m",
            "qx", "qy", "qz", "qw",
        }
        if tracker_serial is not None:
            required.add("tracker_serial")
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise RuntimeError(f"PICO CSV {path} is missing fields: {sorted(missing)}")
        for row in reader:
            serial = row.get("tracker_serial", "")
            if tracker_serial is not None:
                available_serials.add(serial)
                if serial != tracker_serial:
                    continue
            if row.get("valid_numeric", "1") != "1":
                continue
            try:
                timestamp = int(row[timestamp_field])
                position = np.asarray(
                    [float(row[key]) for key in ("x_m", "y_m", "z_m")],
                    dtype=np.float64,
                )
                quaternion = _normalized_quaternion(
                    [float(row[key]) for key in ("qx", "qy", "qz", "qw")]
                )
            except (TypeError, ValueError):
                continue
            if (
                timestamp > 0
                and np.isfinite(position).all()
                and np.max(np.abs(position)) < 10_000.0
                and quaternion is not None
            ):
                rows.append((timestamp, position, quaternion))
    if len(rows) < 10:
        suffix = (
            f" for tracker {tracker_serial!r}; available={sorted(available_serials)!r}"
            if tracker_serial is not None else " for headset"
        )
        raise RuntimeError(f"only {len(rows)} valid PICO poses in {path}{suffix}")
    return _sorted_unique(PoseSeries(
        np.asarray([row[0] for row in rows], dtype=np.int64),
        np.asarray([row[1] for row in rows], dtype=np.float64),
        np.asarray([row[2] for row in rows], dtype=np.float64),
    ))


def load_nokov_pose_csv(
    path: Path,
    rigid_body: str,
    time_field: str = "device_timestamp_raw",
) -> PoseSeries:
    rows: list[tuple[int, np.ndarray, np.ndarray]] = []
    available: set[str] = set()
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {
            time_field, "rigid_body_name", "valid_numeric", "x_mm", "y_mm", "z_mm",
            "qx", "qy", "qz", "qw",
        }
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise RuntimeError(f"NOKOV CSV {path} is missing fields: {sorted(missing)}")
        for row in reader:
            name = row.get("rigid_body_name", "")
            available.add(name)
            if name != rigid_body or row.get("valid_numeric", "1") != "1":
                continue
            try:
                timestamp = int(float(row[time_field]))
                position = 0.001 * np.asarray(
                    [float(row[key]) for key in ("x_mm", "y_mm", "z_mm")],
                    dtype=np.float64,
                )
                quaternion = _normalized_quaternion(
                    [float(row[key]) for key in ("qx", "qy", "qz", "qw")]
                )
            except (TypeError, ValueError):
                continue
            if (
                timestamp > 0
                and np.isfinite(position).all()
                and np.max(np.abs(position)) < 1_000.0
                and quaternion is not None
            ):
                rows.append((timestamp, position, quaternion))
    if len(rows) < 10:
        raise RuntimeError(
            f"only {len(rows)} valid NOKOV poses for {rigid_body!r}; "
            f"available={sorted(available)!r}"
        )
    return _sorted_unique(PoseSeries(
        np.asarray([row[0] for row in rows], dtype=np.int64),
        np.asarray([row[1] for row in rows], dtype=np.float64),
        np.asarray([row[2] for row in rows], dtype=np.float64),
    ))


def pose_matrices(series: PoseSeries) -> np.ndarray:
    result = np.repeat(np.eye(4, dtype=np.float64)[None], len(series.timestamps), axis=0)
    result[:, :3, :3] = Rotation.from_quat(series.quaternions_xyzw).as_matrix()
    result[:, :3, 3] = series.positions_m
    return result


def poses_from_matrices(timestamps: np.ndarray, matrices: np.ndarray) -> PoseSeries:
    return PoseSeries(
        np.asarray(timestamps),
        np.asarray(matrices[:, :3, 3], dtype=np.float64),
        Rotation.from_matrix(matrices[:, :3, :3]).as_quat(),
    )


def inverse_transform(matrix: np.ndarray) -> np.ndarray:
    matrix = np.asarray(matrix, dtype=np.float64)
    result = np.zeros_like(matrix)
    if matrix.ndim == 2:
        result = np.eye(4, dtype=np.float64)
        result[:3, :3] = matrix[:3, :3].T
        result[:3, 3] = -result[:3, :3] @ matrix[:3, 3]
        return result
    result[:, 3, 3] = 1.0
    result[:, :3, :3] = np.swapaxes(matrix[:, :3, :3], 1, 2)
    result[:, :3, 3] = -np.einsum(
        "nij,nj->ni", result[:, :3, :3], matrix[:, :3, 3]
    )
    return result


def remap_pico_raw_to_flu(series: PoseSeries) -> PoseSeries:
    """Apply the same G*T*G^-1 conversion used by pico4/tracker.py."""
    matrices = pose_matrices(series)
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = PICO_RAW_TO_FLU
    converted = transform[None] @ matrices @ inverse_transform(transform)[None]
    return poses_from_matrices(series.timestamps, converted)


def relative_transforms(parent: np.ndarray, child: np.ndarray) -> np.ndarray:
    if parent.shape != child.shape:
        raise ValueError("parent and child pose arrays must have the same shape")
    return inverse_transform(parent) @ child


def slerp_quaternions(
    first: np.ndarray, second: np.ndarray, alpha: np.ndarray
) -> np.ndarray:
    q0 = np.asarray(first, dtype=np.float64)
    q1 = np.asarray(second, dtype=np.float64).copy()
    fraction = np.asarray(alpha, dtype=np.float64).reshape(-1, 1)
    dots_signed = np.sum(q0 * q1, axis=1)
    q1[dots_signed < 0.0] *= -1.0
    dots = np.clip(np.abs(dots_signed), 0.0, 1.0)
    result = np.empty_like(q0)
    linear = dots > 0.9995
    if np.any(linear):
        result[linear] = (
            (1.0 - fraction[linear]) * q0[linear] + fraction[linear] * q1[linear]
        )
    curved = ~linear
    if np.any(curved):
        theta = np.arccos(dots[curved])
        sine = np.sin(theta)
        result[curved] = (
            np.sin((1.0 - fraction[curved]) * theta[:, None]) / sine[:, None]
            * q0[curved]
            + np.sin(fraction[curved] * theta[:, None]) / sine[:, None]
            * q1[curved]
        )
    result /= np.linalg.norm(result, axis=1, keepdims=True)
    return result


def interpolate_pose_series(
    source_time_s: np.ndarray,
    source: PoseSeries,
    target_time_s: np.ndarray,
    max_gap_s: float,
) -> tuple[PoseSeries, np.ndarray, np.ndarray]:
    """Interpolate poses; return poses, validity and bracket size."""
    source_time_s = np.asarray(source_time_s, dtype=np.float64)
    target_time_s = np.asarray(target_time_s, dtype=np.float64)
    right = np.searchsorted(source_time_s, target_time_s, side="right")
    exact_last = np.isclose(target_time_s, source_time_s[-1], rtol=0.0, atol=1e-12)
    right[exact_last] = len(source_time_s) - 1
    left = right - 1
    in_range = (left >= 0) & (right < len(source_time_s))
    safe_left = np.clip(left, 0, len(source_time_s) - 2)
    safe_right = np.clip(right, 1, len(source_time_s) - 1)
    bracket = source_time_s[safe_right] - source_time_s[safe_left]
    alpha = np.divide(
        target_time_s - source_time_s[safe_left],
        bracket,
        out=np.full(len(target_time_s), np.nan),
        where=bracket > 0,
    )
    valid = (
        in_range & (bracket > 0) & (bracket <= max_gap_s)
        & (alpha >= -1e-9) & (alpha <= 1.0 + 1e-9)
    )
    position = np.full((len(target_time_s), 3), np.nan)
    quaternion = np.full((len(target_time_s), 4), np.nan)
    if np.any(valid):
        weight = alpha[valid, None]
        position[valid] = (
            (1.0 - weight) * source.positions_m[safe_left[valid]]
            + weight * source.positions_m[safe_right[valid]]
        )
        quaternion[valid] = slerp_quaternions(
            source.quaternions_xyzw[safe_left[valid]],
            source.quaternions_xyzw[safe_right[valid]],
            alpha[valid],
        )
    return PoseSeries(target_time_s, position, quaternion), valid, bracket


def angular_speed(
    time_s: np.ndarray,
    quaternions_xyzw: np.ndarray,
    max_speed_rad_s: float = 20.0,
) -> tuple[np.ndarray, np.ndarray]:
    time_s = np.asarray(time_s, dtype=np.float64)
    dt = np.diff(time_s)
    dots = np.clip(
        np.abs(np.sum(quaternions_xyzw[:-1] * quaternions_xyzw[1:], axis=1)),
        0.0,
        1.0,
    )
    speed = np.divide(
        2.0 * np.arccos(dots), dt,
        out=np.full(len(dt), np.nan), where=dt > 0,
    )
    positive = dt[dt > 0]
    if len(positive) == 0:
        raise RuntimeError("pose timestamps are not increasing")
    maximum_step = max(0.1, 5.0 * float(np.median(positive)))
    speed[(dt <= 0) | (dt > maximum_step) | (speed < 0) | (speed > max_speed_rad_s)] = np.nan
    return 0.5 * (time_s[:-1] + time_s[1:]), speed


def average_transforms(matrices: np.ndarray) -> np.ndarray:
    if len(matrices) == 0:
        raise ValueError("cannot average zero transforms")
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = Rotation.from_matrix(matrices[:, :3, :3]).mean().as_matrix()
    result[:3, 3] = np.median(matrices[:, :3, 3], axis=0)
    return result


def se3_record(matrix: np.ndarray) -> dict[str, Any]:
    matrix = np.asarray(matrix, dtype=np.float64)
    return {
        "matrix": matrix.tolist(),
        "translation_m": matrix[:3, 3].tolist(),
        "quaternion_xyzw": Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist(),
    }


def transform_from_record(record: dict[str, Any]) -> np.ndarray:
    matrix = np.asarray(record["matrix"], dtype=np.float64)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise RuntimeError("invalid 4x4 transform record")
    return matrix


def pose_errors(reference: np.ndarray, estimate: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    delta = inverse_transform(reference) @ estimate
    position = np.linalg.norm(reference[:, :3, 3] - estimate[:, :3, 3], axis=1)
    rotation = Rotation.from_matrix(delta[:, :3, :3]).magnitude()
    return position, rotation


def metric_summary(values: np.ndarray, scale: float = 1.0) -> dict[str, float]:
    values = np.asarray(values, dtype=np.float64)
    values = values[np.isfinite(values)]
    if len(values) == 0:
        return {"count": 0, "mean": float("nan"), "median": float("nan"), "rms": float("nan"), "p95": float("nan"), "max": float("nan")}
    return {
        "count": int(len(values)),
        "mean": float(np.mean(values) * scale),
        "median": float(np.median(values) * scale),
        "rms": float(np.sqrt(np.mean(values**2)) * scale),
        "p95": float(np.percentile(values, 95) * scale),
        "max": float(np.max(values) * scale),
    }


def build_aligned_pair(
    session_dir: Path,
    sync: dict[str, Any],
    tracker_serial: str,
    nokov_head_rigid_body: str,
    nokov_tracker_rigid_body: str,
    max_gap_s: float = 0.05,
    nokov_pose_csv: Path | None = None,
) -> AlignedPair:
    """Interpolate HMD/NOKOV poses onto one Tracker's exact device timestamps."""
    mapping = sync["time_mapping"]
    pico_origin = int(mapping["pico_origin_timestamp_ns"])
    nokov_origin = int(mapping["nokov_origin_timestamp_raw"])
    nokov_scale = float(mapping["nokov_seconds_per_timestamp_unit"])
    a = float(mapping.get("a", 1.0))
    b_s = float(mapping["b_s"])
    time_field = str(mapping["nokov_origin_field"])
    session_dir = session_dir.resolve()

    pico_head = remap_pico_raw_to_flu(
        load_pico_pose_csv(session_dir / "pico" / "pico_head_poses.csv")
    )
    pico_tracker = remap_pico_raw_to_flu(load_pico_pose_csv(
        session_dir / "pico" / "pico_tracker_poses.csv", tracker_serial
    ))
    nokov_csv = (
        nokov_pose_csv.resolve()
        if nokov_pose_csv is not None
        else session_dir / "nokov" / "nokov_rigid_bodies.csv"
    )
    nokov_head = load_nokov_pose_csv(nokov_csv, nokov_head_rigid_body, time_field)
    nokov_tracker = load_nokov_pose_csv(nokov_csv, nokov_tracker_rigid_body, time_field)

    pico_relative = (pico_tracker.timestamps - pico_origin).astype(np.float64) * 1e-9
    target_nokov = a * pico_relative + b_s
    pico_head_time = (pico_head.timestamps - pico_origin).astype(np.float64) * 1e-9
    nokov_head_time = (nokov_head.timestamps - nokov_origin).astype(np.float64) * nokov_scale
    nokov_tracker_time = (
        nokov_tracker.timestamps - nokov_origin
    ).astype(np.float64) * nokov_scale

    pico_head_at, valid_ph, gap_ph = interpolate_pose_series(
        pico_head_time, pico_head, pico_relative, max_gap_s
    )
    nokov_head_at, valid_nh, gap_nh = interpolate_pose_series(
        nokov_head_time, nokov_head, target_nokov, max_gap_s
    )
    nokov_tracker_at, valid_nt, gap_nt = interpolate_pose_series(
        nokov_tracker_time, nokov_tracker, target_nokov, max_gap_s
    )
    valid = valid_ph & valid_nh & valid_nt
    if int(np.count_nonzero(valid)) < 30:
        raise RuntimeError(
            f"only {np.count_nonzero(valid)} aligned rows for Tracker {tracker_serial!r} "
            f"and NOKOV body {nokov_tracker_rigid_body!r}"
        )
    return AlignedPair(
        pico_timestamps_ns=pico_tracker.timestamps[valid],
        pico_relative_s=pico_relative[valid],
        nokov_target_relative_s=target_nokov[valid],
        pico_head=pose_matrices(pico_head_at.subset(valid)),
        pico_tracker=pose_matrices(pico_tracker.subset(valid)),
        nokov_head_rigid=pose_matrices(nokov_head_at.subset(valid)),
        nokov_tracker_rigid=pose_matrices(nokov_tracker_at.subset(valid)),
        maximum_bracket_gap_s=np.maximum.reduce(
            [gap_ph[valid], gap_nh[valid], gap_nt[valid]]
        ),
    )


def write_json(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
