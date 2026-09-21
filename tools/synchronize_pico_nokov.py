#!/usr/bin/env python3
"""Estimate PICO-to-NOKOV clock offset from head-relative Tracker rotation."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import (
    angular_speed,
    interpolate_pose_series,
    load_nokov_pose_csv,
    load_pico_pose_csv,
    pose_matrices,
    relative_transforms,
    remap_pico_raw_to_flu,
    write_json,
)
from synchronize_ego_imu_nokov import estimate_offset, uniform_signal


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--pico-tracker-serial", required=True)
    parser.add_argument("--nokov-head-rigid-body", required=True)
    parser.add_argument("--nokov-tracker-rigid-body", required=True)
    parser.add_argument(
        "--nokov-rigid-body-csv", type=Path,
        help="use a cleaned NOKOV rigid-body CSV instead of nokov/nokov_rigid_bodies.csv",
    )
    parser.add_argument(
        "--nokov-time-field", default="device_timestamp_raw",
        choices=("device_timestamp_raw", "receive_perf_ns", "receive_unix_ns"),
    )
    parser.add_argument(
        "--nokov-time-scale", type=float, default=None,
        help="seconds per NOKOV unit; defaults to 1e-3 for device timestamp and 1e-9 for receive_*_ns",
    )
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--resample-hz", type=float, default=100.0)
    parser.add_argument("--smooth-ms", type=float, default=80.0)
    parser.add_argument("--max-offset-s", type=float, default=30.0)
    parser.add_argument("--min-overlap-s", type=float, default=8.0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--max-angular-speed-rad-s", type=float, default=15.0)
    parser.add_argument("--min-correlation", type=float, default=0.90)
    parser.add_argument("--min-peak-margin", type=float, default=0.03)
    parser.add_argument(
        "--host-time-prior", action="store_true",
        help=(
            "fit both device clocks to this PC's perf_counter clock, then refine only a "
            "small residual delay by motion correlation"
        ),
    )
    parser.add_argument("--host-residual-window-ms", type=float, default=100.0)
    parser.add_argument("--host-residual-step-ms", type=float, default=1.0)
    parser.add_argument("--no-plot", action="store_true")
    return parser.parse_args()


def _read_host_clock_rows(
    path: Path,
    device_field: str,
    host_field: str,
    selector_field: str,
    selector_value: str,
    device_scale: float,
) -> tuple[np.ndarray, np.ndarray]:
    device: list[int] = []
    host: list[int] = []
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            if row.get(selector_field) != selector_value or row.get("valid_numeric") != "1":
                continue
            try:
                device_value = int(row[device_field])
                host_value = int(row[host_field])
            except (KeyError, TypeError, ValueError) as exc:
                raise RuntimeError(f"invalid host-clock row in {path}: {exc}") from exc
            if device and device_value == device[-1]:
                continue
            device.append(device_value)
            host.append(host_value)
    if len(device) < 30:
        raise RuntimeError(f"only {len(device)} host-clock rows in {path}")
    device_relative_s = (
        np.asarray(device, dtype=np.int64) - device[0]
    ).astype(np.float64) * device_scale
    return device_relative_s, np.asarray(host, dtype=np.int64)


def _robust_affine_clock_fit(
    device_relative_s: np.ndarray,
    host_relative_s: np.ndarray,
) -> tuple[float, float, np.ndarray, np.ndarray]:
    keep = np.ones(len(device_relative_s), dtype=bool)
    slope = 1.0
    intercept = float(host_relative_s[0])
    residual = np.zeros(len(device_relative_s), dtype=np.float64)
    for _ in range(6):
        design = np.column_stack([
            device_relative_s[keep], np.ones(int(np.count_nonzero(keep)))
        ])
        slope, intercept = np.linalg.lstsq(
            design, host_relative_s[keep], rcond=None
        )[0]
        residual = host_relative_s - (slope * device_relative_s + intercept)
        center = float(np.median(residual[keep]))
        mad = float(np.median(np.abs(residual[keep] - center)))
        if mad <= 1e-12:
            break
        updated = np.abs(residual - center) <= 5.0 * 1.4826 * mad
        if np.array_equal(updated, keep) or int(np.count_nonzero(updated)) < 20:
            break
        keep = updated
    return float(slope), float(intercept), residual, keep


def host_clock_prior(
    pico_csv: Path,
    nokov_csv: Path,
    pico_serial: str,
    nokov_rigid_body: str,
    nokov_scale: float,
) -> tuple[float, float, dict[str, object]]:
    pico_device_s, pico_host_ns = _read_host_clock_rows(
        pico_csv, "motion_timestamp_ns", "host_receive_perf_ns",
        "tracker_serial", pico_serial, 1e-9,
    )
    nokov_device_s, nokov_host_ns = _read_host_clock_rows(
        nokov_csv, "device_timestamp_raw", "receive_perf_ns",
        "rigid_body_name", nokov_rigid_body, nokov_scale,
    )
    common_host_origin = min(int(pico_host_ns[0]), int(nokov_host_ns[0]))
    pico_host_s = (pico_host_ns - common_host_origin).astype(np.float64) * 1e-9
    nokov_host_s = (nokov_host_ns - common_host_origin).astype(np.float64) * 1e-9
    pico_slope, pico_intercept, pico_residual, pico_keep = _robust_affine_clock_fit(
        pico_device_s, pico_host_s
    )
    nokov_slope, nokov_intercept, nokov_residual, nokov_keep = _robust_affine_clock_fit(
        nokov_device_s, nokov_host_s
    )
    a_host = pico_slope / nokov_slope
    b_host = (pico_intercept - nokov_intercept) / nokov_slope

    def residual_report(residual: np.ndarray, keep: np.ndarray) -> dict[str, float | int]:
        values_ms = residual[keep] * 1000.0
        return {
            "row_count": int(len(residual)),
            "inlier_count": int(np.count_nonzero(keep)),
            "residual_std_ms": float(np.std(values_ms)),
            "residual_p95_absolute_ms": float(np.percentile(np.abs(values_ms), 95)),
            "residual_max_absolute_ms": float(np.max(np.abs(values_ms))),
        }

    return float(a_host), float(b_host), {
        "clock": "local time.perf_counter_ns / CLOCK_MONOTONIC-family",
        "equation": "nokov_relative_s = a_host * pico_relative_s + b_host_s",
        "a_host": float(a_host),
        "b_host_s": float(b_host),
        "pico_device_to_host_slope": pico_slope,
        "nokov_device_to_host_slope": nokov_slope,
        "relative_clock_rate_ppm": float((a_host - 1.0) * 1e6),
        "pico_host_fit": residual_report(pico_residual, pico_keep),
        "nokov_host_fit": residual_report(nokov_residual, nokov_keep),
    }


def refine_offset_near_host_prior(
    pico_grid: np.ndarray,
    pico_signal: np.ndarray,
    nokov_grid: np.ndarray,
    nokov_signal: np.ndarray,
    a_host: float,
    b_host_s: float,
    window_s: float,
    step_s: float,
    min_overlap_s: float,
) -> tuple[float, float, np.ndarray, np.ndarray]:
    residuals = np.arange(-window_s, window_s + 0.5 * step_s, step_s)
    correlations = np.full(len(residuals), np.nan, dtype=np.float64)
    minimum_rows = max(3, int(round(min_overlap_s / np.median(np.diff(pico_grid)))))
    for index, residual_s in enumerate(residuals):
        target = a_host * pico_grid + b_host_s + residual_s
        valid = (target >= nokov_grid[0]) & (target <= nokov_grid[-1])
        if int(np.count_nonzero(valid)) < minimum_rows:
            continue
        correlations[index] = np.corrcoef(
            pico_signal[valid], np.interp(target[valid], nokov_grid, nokov_signal)
        )[0, 1]
    finite = np.isfinite(correlations)
    if not np.any(finite):
        raise RuntimeError("no host-prior residual candidate has enough overlap")
    best_index = int(np.nanargmax(correlations))
    refined_residual = float(residuals[best_index])
    if 0 < best_index < len(correlations) - 1:
        left, center, right = correlations[best_index - 1:best_index + 2]
        if np.isfinite([left, center, right]).all():
            curvature = left - 2.0 * center + right
            if abs(curvature) > 1e-12:
                delta = 0.5 * (left - right) / curvature
                if abs(delta) <= 1.0:
                    refined_residual += float(delta * step_s)
    final_offset = b_host_s + refined_residual
    target = a_host * pico_grid + final_offset
    valid = (target >= nokov_grid[0]) & (target <= nokov_grid[-1])
    refined_correlation = float(np.corrcoef(
        pico_signal[valid], np.interp(target[valid], nokov_grid, nokov_signal)
    )[0, 1])
    return final_offset, refined_correlation, residuals, correlations


def relative_rotation_signal(
    parent,
    child,
    seconds_per_timestamp_unit: float,
    max_gap_s: float,
    max_speed: float,
) -> tuple[np.ndarray, np.ndarray, dict[str, float]]:
    origin = int(child.timestamps[0])
    child_time = (child.timestamps - origin).astype(np.float64) * seconds_per_timestamp_unit
    parent_time = (parent.timestamps - origin).astype(np.float64) * seconds_per_timestamp_unit
    parent_at_child, valid, bracket = interpolate_pose_series(
        parent_time, parent, child_time, max_gap_s
    )
    valid &= np.isfinite(parent_at_child.positions_m).all(axis=1)
    if int(np.count_nonzero(valid)) < 20:
        raise RuntimeError(
            f"only {np.count_nonzero(valid)} parent/child pose pairs after interpolation"
        )
    child_valid = child.subset(valid)
    parent_valid = parent_at_child.subset(valid)
    time_valid = child_time[valid]
    relative = relative_transforms(
        pose_matrices(parent_valid), pose_matrices(child_valid)
    )
    quaternion = Rotation.from_matrix(relative[:, :3, :3]).as_quat()
    speed_time, speed = angular_speed(time_valid, quaternion, max_speed)
    keep = np.isfinite(speed)
    if int(np.count_nonzero(keep)) < 20:
        raise RuntimeError("too few valid head-relative angular-speed samples")
    gaps = bracket[valid]
    duration = float(time_valid[-1] - time_valid[0])
    return speed_time[keep], speed[keep], {
        "pose_rows": int(len(child.timestamps)),
        "valid_relative_pose_rows": int(np.count_nonzero(valid)),
        "duration_s": duration,
        "observed_pose_rate_hz": (
            float(np.count_nonzero(valid) - 1) / duration if duration > 0 else float("nan")
        ),
        "interpolation_gap_median_ms": float(np.median(gaps) * 1000.0),
        "interpolation_gap_p95_ms": float(np.percentile(gaps, 95) * 1000.0),
    }


def write_aligned_csv(
    path: Path,
    pico_grid: np.ndarray,
    pico_signal: np.ndarray,
    nokov_grid: np.ndarray,
    nokov_signal: np.ndarray,
    offset_s: float,
    pico_origin_ns: int,
    nokov_origin_raw: int,
    nokov_scale: float,
    clock_scale: float = 1.0,
) -> tuple[int, float]:
    target = clock_scale * pico_grid + offset_s
    valid = (target >= nokov_grid[0]) & (target <= nokov_grid[-1])
    aligned = np.full(len(target), np.nan)
    aligned[valid] = np.interp(target[valid], nokov_grid, nokov_signal)
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        fields = (
            "pico_relative_s", "pico_timestamp_ns", "pico_relative_angular_speed_rad_s",
            "nokov_target_relative_s", "nokov_target_timestamp_raw",
            "nokov_relative_angular_speed_rad_s", "valid_overlap",
        )
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for index in range(len(target)):
            writer.writerow({
                "pico_relative_s": f"{pico_grid[index]:.9f}",
                "pico_timestamp_ns": pico_origin_ns + int(round(pico_grid[index] * 1e9)),
                "pico_relative_angular_speed_rad_s": f"{pico_signal[index]:.9f}",
                "nokov_target_relative_s": f"{target[index]:.9f}",
                "nokov_target_timestamp_raw": f"{nokov_origin_raw + target[index] / nokov_scale:.6f}",
                "nokov_relative_angular_speed_rad_s": (
                    f"{aligned[index]:.9f}" if valid[index] else ""
                ),
                "valid_overlap": int(valid[index]),
            })
    correlation = float(np.corrcoef(pico_signal[valid], aligned[valid])[0, 1])
    return int(np.count_nonzero(valid)), correlation


def save_plot(
    path: Path,
    pico_grid: np.ndarray,
    pico_signal: np.ndarray,
    nokov_grid: np.ndarray,
    nokov_signal: np.ndarray,
    offset_s: float,
    clock_scale: float = 1.0,
) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:  # pragma: no cover - environment dependent
        raise RuntimeError("matplotlib is required unless --no-plot is used") from exc
    figure, axis = plt.subplots(figsize=(12, 5))
    axis.plot(pico_grid, pico_signal, label="PICO: HMD-relative Tracker")
    axis.plot(
        (nokov_grid - offset_s) / clock_scale,
        nokov_signal,
        label="NOKOV: HMD-rigid-relative Tracker-rigid",
    )
    axis.set_xlabel("PICO relative time (s)")
    axis.set_ylabel("angular speed (rad/s)")
    axis.grid(alpha=0.3)
    axis.legend()
    figure.tight_layout()
    figure.savefig(path, dpi=150)
    plt.close(figure)


def main() -> int:
    args = parse_args()
    if min(
        args.resample_hz, args.max_offset_s, args.min_overlap_s,
        args.max_interpolation_gap_s, args.max_angular_speed_rad_s,
        args.host_residual_window_ms, args.host_residual_step_ms,
    ) <= 0:
        print("[FAIL] rate, limits, overlap and interpolation gap must be positive", file=sys.stderr)
        return 2
    if not (0.0 < args.min_correlation <= 1.0) or args.min_peak_margin < 0:
        print("[FAIL] correlation must be in (0,1] and peak margin non-negative", file=sys.stderr)
        return 2
    if args.host_time_prior and args.nokov_time_field != "device_timestamp_raw":
        print(
            "[FAIL] --host-time-prior requires --nokov-time-field=device_timestamp_raw",
            file=sys.stderr,
        )
        return 2
    session = args.session_dir.resolve()
    pico_dir = session / "pico"
    nokov_csv = (
        args.nokov_rigid_body_csv.resolve()
        if args.nokov_rigid_body_csv
        else session / "nokov" / "nokov_rigid_bodies.csv"
    )
    output = (args.output_dir or session / "synchronization").resolve()
    output.mkdir(parents=True, exist_ok=True)
    nokov_scale = args.nokov_time_scale
    if nokov_scale is None:
        nokov_scale = 1e-9 if args.nokov_time_field.endswith("_ns") else 1e-3

    try:
        pico_head = remap_pico_raw_to_flu(load_pico_pose_csv(pico_dir / "pico_head_poses.csv"))
        pico_tracker = remap_pico_raw_to_flu(load_pico_pose_csv(
            pico_dir / "pico_tracker_poses.csv", args.pico_tracker_serial
        ))
        nokov_head = load_nokov_pose_csv(
            nokov_csv, args.nokov_head_rigid_body, args.nokov_time_field
        )
        nokov_tracker = load_nokov_pose_csv(
            nokov_csv, args.nokov_tracker_rigid_body, args.nokov_time_field
        )
        pico_time, pico_speed, pico_stats = relative_rotation_signal(
            pico_head, pico_tracker, 1e-9, args.max_interpolation_gap_s,
            args.max_angular_speed_rad_s,
        )
        nokov_time, nokov_speed, nokov_stats = relative_rotation_signal(
            nokov_head, nokov_tracker, nokov_scale, args.max_interpolation_gap_s,
            args.max_angular_speed_rad_s,
        )
        pico_grid, pico_uniform = uniform_signal(
            pico_time, pico_speed, args.resample_hz, args.smooth_ms
        )
        nokov_grid, nokov_uniform = uniform_signal(
            nokov_time, nokov_speed, args.resample_hz, args.smooth_ms
        )
        (
            global_offset_s, global_best_correlation, _global_second_correlation,
            _global_correlation_margin, global_candidate_offsets,
            global_candidate_correlations,
        ) = estimate_offset(
            pico_uniform, nokov_uniform, args.resample_hz,
            args.max_offset_s, args.min_overlap_s,
        )
        clock_scale = 1.0
        host_prior = None
        if args.host_time_prior:
            clock_scale, host_offset_s, host_prior = host_clock_prior(
                pico_dir / "pico_tracker_poses.csv",
                nokov_csv,
                args.pico_tracker_serial,
                args.nokov_tracker_rigid_body,
                nokov_scale,
            )
            (
                offset_s, best_correlation, residual_candidates,
                candidate_correlations,
            ) = refine_offset_near_host_prior(
                pico_grid,
                pico_uniform,
                nokov_grid,
                nokov_uniform,
                clock_scale,
                host_offset_s,
                args.host_residual_window_ms * 1e-3,
                args.host_residual_step_ms * 1e-3,
                args.min_overlap_s,
            )
            candidate_offsets = host_offset_s + residual_candidates
            host_prior["residual_search_window_ms"] = args.host_residual_window_ms
            host_prior["residual_search_step_ms"] = args.host_residual_step_ms
            host_prior["refined_residual_delay_ms"] = float(
                (offset_s - host_offset_s) * 1000.0
            )
            host_prior["refined_b_s"] = float(offset_s)
            host_prior["global_unconstrained_b_s_for_comparison"] = float(global_offset_s)
            host_prior["global_unconstrained_correlation_for_comparison"] = float(
                global_best_correlation
            )
        else:
            offset_s = global_offset_s
            best_correlation = global_best_correlation
            candidate_offsets = global_candidate_offsets
            candidate_correlations = global_candidate_correlations

        far = np.abs(global_candidate_offsets - offset_s) > 1.0
        second_correlation = (
            float(np.max(global_candidate_correlations[far]))
            if np.any(far) else float("nan")
        )
        correlation_margin = (
            float(best_correlation - second_correlation)
            if math.isfinite(second_correlation) else float("nan")
        )
        aligned_path = output / "pico_nokov_aligned_signals.csv"
        overlap_rows, aligned_correlation = write_aligned_csv(
            aligned_path, pico_grid, pico_uniform, nokov_grid, nokov_uniform,
            offset_s, int(pico_tracker.timestamps[0]), int(nokov_tracker.timestamps[0]),
            nokov_scale, clock_scale,
        )
        candidate_path = output / "pico_nokov_offset_candidates.csv"
        with candidate_path.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("offset_s", "correlation"))
            writer.writerows(zip(candidate_offsets, candidate_correlations))
        if not args.no_plot:
            save_plot(
                output / "pico_nokov_sync.png", pico_grid, pico_uniform,
                nokov_grid, nokov_uniform, offset_s, clock_scale,
            )
    except Exception as exc:
        print(f"[FAIL] synchronization failed: {exc}", file=sys.stderr)
        return 2

    quality_ok = bool(
        math.isfinite(aligned_correlation) and aligned_correlation >= args.min_correlation
        and math.isfinite(correlation_margin) and correlation_margin >= args.min_peak_margin
    )
    report = {
        "schema": "pico_nokov_time_synchronization_v1",
        "status": "ok" if quality_ok else "needs_review",
        "time_mapping": {
            "equation": "nokov_relative_s = a * pico_relative_s + b_s",
            "a": clock_scale,
            "b_s": offset_s,
            "pico_origin_timestamp_ns": int(pico_tracker.timestamps[0]),
            "nokov_origin_timestamp_raw": int(nokov_tracker.timestamps[0]),
            "nokov_origin_field": args.nokov_time_field,
            "nokov_seconds_per_timestamp_unit": nokov_scale,
        },
        "signal": {
            "type": "head-relative Tracker angular-speed magnitude",
            "pico_tracker_serial": args.pico_tracker_serial,
            "nokov_head_rigid_body": args.nokov_head_rigid_body,
            "nokov_tracker_rigid_body": args.nokov_tracker_rigid_body,
            "resample_hz": args.resample_hz,
            "smooth_ms": args.smooth_ms,
            "synchronization_strategy": (
                "host_monotonic_affine_prior_plus_local_motion_refinement"
                if args.host_time_prior else "global_motion_correlation"
            ),
            "nokov_rigid_body_csv": str(nokov_csv),
        },
        "host_time_prior": host_prior,
        "quality": {
            "best_correlation": best_correlation,
            "second_peak_correlation_outside_1s": second_correlation,
            "correlation_margin": correlation_margin,
            "aligned_correlation": aligned_correlation,
            "overlap_rows": overlap_rows,
            "minimum_aligned_correlation": args.min_correlation,
            "minimum_peak_margin": args.min_peak_margin,
        },
        "pico": pico_stats,
        "nokov": nokov_stats,
        "files": {
            "aligned_signals": aligned_path.name,
            "offset_candidates": candidate_path.name,
            "plot": None if args.no_plot else "pico_nokov_sync.png",
        },
    }
    report_path = output / "pico_nokov_sync.json"
    write_json(report_path, report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Synchronization report: {report_path}")
    return 0 if quality_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
