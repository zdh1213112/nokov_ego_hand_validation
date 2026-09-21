#!/usr/bin/env python3
"""Jointly calibrate HMD and left/right Tracker rigid-body mount extrinsics.

For each side s, synchronized relative poses satisfy

    C_s(i) X_s = X_H Q_s(i)

where C_s=T_BH_Bs comes from NOKOV, Q_s=T_H_Ts comes from PICO,
X_H=T_BH_H, and X_s=T_Bs_Ts. All transforms map the right-hand frame into
the left-hand frame named by the subscripts.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from calibrate_ego_vio_nokov import solve_x
from pico_tracker_validation_core import (
    AlignedPair,
    average_transforms,
    build_aligned_pair,
    inverse_transform,
    metric_summary,
    pose_errors,
    relative_transforms,
    se3_record,
    write_json,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--sync-json", type=Path)
    parser.add_argument("--nokov-head-rigid-body", required=True)
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument(
        "--pair", action="append", required=True, metavar="NAME,PICO_SERIAL,NOKOV_RIGID",
        help="repeat for left and right Tracker",
    )
    parser.add_argument("--output", type=Path)
    parser.add_argument("--calibration-fraction", type=float, default=0.7)
    parser.add_argument("--pair-stride", type=int, default=5)
    parser.add_argument("--optimization-stride", type=int, default=2)
    parser.add_argument("--min-pair-rotation-deg", type=float, default=3.0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--position-scale-m", type=float, default=0.01)
    parser.add_argument("--rotation-scale-deg", type=float, default=1.0)
    parser.add_argument(
        "--allow-needs-review-sync", action="store_true",
        help="diagnostic only: continue when synchronization status is not ok",
    )
    return parser.parse_args()


def parse_pairs(values: list[str]) -> list[dict[str, str]]:
    result: list[dict[str, str]] = []
    names: set[str] = set()
    serials: set[str] = set()
    for value in values:
        parts = [part.strip() for part in value.split(",")]
        if len(parts) != 3 or not all(parts):
            raise RuntimeError(
                f"invalid --pair {value!r}; expected NAME,PICO_SERIAL,NOKOV_RIGID"
            )
        name, serial, rigid = parts
        if name in names:
            raise RuntimeError(f"duplicate pair name {name!r}")
        if serial in serials:
            raise RuntimeError(f"Tracker serial {serial!r} appears more than once")
        names.add(name)
        serials.add(serial)
        result.append({"name": name, "tracker_serial": serial, "nokov_rigid_body": rigid})
    return result


def calibration_mask(data: AlignedPair, fraction: float) -> np.ndarray:
    beginning = float(data.pico_relative_s[0])
    end = float(data.pico_relative_s[-1])
    boundary = beginning + fraction * (end - beginning)
    return data.pico_relative_s <= boundary


def motion_pairs_by_time(
    first: np.ndarray,
    second: np.ndarray,
    time_s: np.ndarray,
    selection: np.ndarray,
    stride: int,
    minimum_rotation_rad: float,
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    indices = np.flatnonzero(selection)
    if len(indices) < 30:
        raise RuntimeError(f"only {len(indices)} calibration poses")
    begin, end = int(indices[0]), int(indices[-1]) + 1
    motions_first: list[np.ndarray] = []
    motions_second: list[np.ndarray] = []
    for lag_s in (0.25, 0.5, 1.0, 2.0, 4.0):
        for index in range(begin, end, stride):
            target = time_s[index] + lag_s
            other = int(np.searchsorted(time_s, target, side="left"))
            if other >= end:
                continue
            motion_first = inverse_transform(first[index]) @ first[other]
            angle = Rotation.from_matrix(motion_first[:3, :3]).magnitude()
            if angle < minimum_rotation_rad:
                continue
            motions_first.append(motion_first)
            motions_second.append(inverse_transform(second[index]) @ second[other])
    if len(motions_first) < 20:
        raise RuntimeError(
            f"only {len(motions_first)} sufficiently rotated motion pairs; "
            "repeat calibration with richer rotation about all three axes"
        )
    return motions_first, motions_second


def matrix_to_parameters(matrix: np.ndarray) -> np.ndarray:
    return np.r_[
        Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]
    ]


def parameters_to_matrix(values: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = Rotation.from_rotvec(values[:3]).as_matrix()
    result[:3, 3] = values[3:6]
    return result


def closure_errors(
    c: np.ndarray, q: np.ndarray, x_h: np.ndarray, x_s: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    left = c @ x_s
    right = x_h[None] @ q
    return pose_errors(left, right)


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def split_stability(
    c: np.ndarray,
    q: np.ndarray,
    time_s: np.ndarray,
    calibration: np.ndarray,
    stride: int,
    minimum_rotation_rad: float,
) -> dict[str, Any]:
    selected_time = time_s[calibration]
    midpoint = 0.5 * (float(selected_time[0]) + float(selected_time[-1]))
    solutions: list[tuple[np.ndarray, np.ndarray]] = []
    for mask in (
        calibration & (time_s <= midpoint),
        calibration & (time_s > midpoint),
    ):
        motions_c, motions_q = motion_pairs_by_time(
            c, q, time_s, mask, stride, minimum_rotation_rad
        )
        x_s, _diagnostics = solve_x(motions_c, motions_q)
        x_h = average_transforms(c[mask] @ x_s[None] @ inverse_transform(q[mask]))
        solutions.append((x_h, x_s))
    x_h_position, x_h_rotation = pose_errors(
        solutions[0][0][None], solutions[1][0][None]
    )
    x_s_position, x_s_rotation = pose_errors(
        solutions[0][1][None], solutions[1][1][None]
    )
    return {
        "split_time_pico_relative_s": midpoint,
        "T_BH_H_first_half": se3_record(solutions[0][0]),
        "T_BH_H_second_half": se3_record(solutions[1][0]),
        "T_Bs_Ts_first_half": se3_record(solutions[0][1]),
        "T_Bs_Ts_second_half": se3_record(solutions[1][1]),
        "head_extrinsic_difference_mm": float(x_h_position[0] * 1000.0),
        "head_extrinsic_difference_deg": float(np.degrees(x_h_rotation[0])),
        "tracker_extrinsic_difference_mm": float(x_s_position[0] * 1000.0),
        "tracker_extrinsic_difference_deg": float(np.degrees(x_s_rotation[0])),
    }


def main() -> int:
    args = parse_args()
    try:
        pairs = parse_pairs(args.pair)
    except RuntimeError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 2
    if not (
        0.2 <= args.calibration_fraction <= 0.9
        and args.pair_stride > 0 and args.optimization_stride > 0
        and args.max_interpolation_gap_s > 0 and args.position_scale_m > 0
        and args.rotation_scale_deg > 0
    ):
        print("[FAIL] invalid calibration fraction, stride, gap or residual scale", file=sys.stderr)
        return 2
    session = args.session_dir.resolve()
    sync_path = (args.sync_json or session / "synchronization" / "pico_nokov_sync.json").resolve()
    nokov_pose_path = (
        args.nokov_rigid_body_csv.resolve()
        if args.nokov_rigid_body_csv is not None
        else session / "nokov" / "nokov_rigid_bodies.csv"
    )
    output = (
        args.output or session / "calibration" / "pico_nokov_mount_extrinsics.json"
    ).resolve()
    try:
        sync = json.loads(sync_path.read_text(encoding="utf-8-sig"))
        if sync.get("status") != "ok" and not args.allow_needs_review_sync:
            raise RuntimeError(
                "synchronization status is not ok; inspect the sync plot or use "
                "--allow-needs-review-sync for diagnostics only"
            )
        datasets: dict[str, dict[str, Any]] = {}
        initial_x_h: list[np.ndarray] = []
        initial_x_h_by_name: dict[str, np.ndarray] = {}
        initial_diagnostics: dict[str, Any] = {}
        for pair in pairs:
            data = build_aligned_pair(
                session, sync, pair["tracker_serial"], args.nokov_head_rigid_body,
                pair["nokov_rigid_body"], args.max_interpolation_gap_s,
                nokov_pose_csv=args.nokov_rigid_body_csv,
            )
            c = relative_transforms(data.nokov_head_rigid, data.nokov_tracker_rigid)
            q = relative_transforms(data.pico_head, data.pico_tracker)
            selected = calibration_mask(data, args.calibration_fraction)
            motions_c, motions_q = motion_pairs_by_time(
                c, q, data.pico_relative_s, selected, args.pair_stride,
                np.deg2rad(args.min_pair_rotation_deg),
            )
            x_s, diagnostics = solve_x(motions_c, motions_q)
            x_h_samples = c[selected] @ x_s[None] @ inverse_transform(q[selected])
            x_h = average_transforms(x_h_samples)
            initial_x_h.append(x_h)
            initial_x_h_by_name[pair["name"]] = x_h
            initial_diagnostics[pair["name"]] = diagnostics
            datasets[pair["name"]] = {
                "definition": pair,
                "data": data,
                "c": c,
                "q": q,
                "calibration": selected,
                "x_s_initial": x_s,
            }

        shared_x_h_initial = average_transforms(np.asarray(initial_x_h))
        initial_parameters = [matrix_to_parameters(shared_x_h_initial)]
        for pair in pairs:
            initial_parameters.append(
                matrix_to_parameters(datasets[pair["name"]]["x_s_initial"])
            )
        x0 = np.concatenate(initial_parameters)
        rotation_scale_rad = np.deg2rad(args.rotation_scale_deg)

        def residual(parameters: np.ndarray) -> np.ndarray:
            x_h = parameters_to_matrix(parameters[:6])
            rows: list[np.ndarray] = []
            for pair_index, pair in enumerate(pairs):
                item = datasets[pair["name"]]
                x_s = parameters_to_matrix(parameters[6 * (pair_index + 1):6 * (pair_index + 2)])
                selected_indices = np.flatnonzero(item["calibration"])[::args.optimization_stride]
                left = item["c"][selected_indices] @ x_s[None]
                right = x_h[None] @ item["q"][selected_indices]
                delta = inverse_transform(left) @ right
                rows.append(delta[:, :3, 3].reshape(-1) / args.position_scale_m)
                rows.append(
                    Rotation.from_matrix(delta[:, :3, :3]).as_rotvec().reshape(-1)
                    / rotation_scale_rad
                )
            return np.concatenate(rows)

        solution = least_squares(
            residual, x0, loss="soft_l1", f_scale=1.0, max_nfev=1000
        )
        x_h = parameters_to_matrix(solution.x[:6])
        calibrated_x_s = {
            pair["name"]: parameters_to_matrix(
                solution.x[6 * (index + 1):6 * (index + 2)]
            )
            for index, pair in enumerate(pairs)
        }
    except Exception as exc:
        print(f"[FAIL] external calibration failed: {exc}", file=sys.stderr)
        return 2

    pair_records: dict[str, Any] = {}
    heldout_p95_position_mm: list[float] = []
    heldout_p95_rotation_deg: list[float] = []
    for pair in pairs:
        item = datasets[pair["name"]]
        cal = item["calibration"]
        hold = ~cal
        x_s = calibrated_x_s[pair["name"]]
        cal_position, cal_rotation = closure_errors(
            item["c"][cal], item["q"][cal], x_h, x_s
        )
        hold_position, hold_rotation = closure_errors(
            item["c"][hold], item["q"][hold], x_h, x_s
        )
        hold_pos_summary = metric_summary(hold_position, 1000.0)
        hold_rot_summary = metric_summary(hold_rotation, 180.0 / np.pi)
        heldout_p95_position_mm.append(hold_pos_summary["p95"])
        heldout_p95_rotation_deg.append(hold_rot_summary["p95"])
        data = item["data"]
        try:
            stability = split_stability(
                item["c"], item["q"], data.pico_relative_s, cal,
                args.pair_stride, np.deg2rad(args.min_pair_rotation_deg),
            )
        except RuntimeError as exc:
            stability = {"status": "unavailable", "reason": str(exc)}
        pair_records[pair["name"]] = {
            "pico_tracker_serial": pair["tracker_serial"],
            "nokov_tracker_rigid_body": pair["nokov_rigid_body"],
            "T_Bs_Ts": se3_record(x_s),
            "initial_ax_xb_diagnostics": initial_diagnostics[pair["name"]],
            "aligned_rows": int(len(data.pico_relative_s)),
            "calibration_rows": int(np.count_nonzero(cal)),
            "heldout_rows": int(np.count_nonzero(hold)),
            "maximum_interpolation_gap_p95_ms": float(
                np.percentile(data.maximum_bracket_gap_s, 95) * 1000.0
            ),
            "closure_error": {
                "calibration_position_mm": metric_summary(cal_position, 1000.0),
                "calibration_rotation_deg": metric_summary(cal_rotation, 180.0 / np.pi),
                "heldout_position_mm": hold_pos_summary,
                "heldout_rotation_deg": hold_rot_summary,
            },
            "first_half_second_half_stability": stability,
        }

    initial_head_consistency: dict[str, Any] = {}
    if len(pairs) >= 2:
        reference_name = pairs[0]["name"]
        for pair in pairs[1:]:
            name = pair["name"]
            position, rotation = pose_errors(
                initial_x_h_by_name[reference_name][None], initial_x_h_by_name[name][None]
            )
            initial_head_consistency[f"{reference_name}_vs_{name}"] = {
                "position_difference_mm": float(position[0] * 1000.0),
                "rotation_difference_deg": float(np.degrees(rotation[0])),
            }

    quality_ok = bool(
        solution.success
        and all(value <= 30.0 for value in heldout_p95_position_mm)
        and all(value <= 5.0 for value in heldout_p95_rotation_deg)
    )
    report = {
        "schema": "pico_nokov_joint_mount_extrinsics_v1",
        "status": "ok" if quality_ok else "needs_review",
        "transform_convention": "T_A_B maps coordinates from B into A",
        "coordinate_frames": {
            "P": "PICO tracking world after the same raw-to-FLU basis change as tracker.py",
            "H": "PICO headset device frame",
            "BH": f"NOKOV headset rigid body {args.nokov_head_rigid_body!r}",
        },
        "equation": "T_BH_Bs * X_s = X_H * T_H_Ts",
        "nokov_head_rigid_body": args.nokov_head_rigid_body,
        "T_BH_H": se3_record(x_h),
        "pairs": pair_records,
        "data_split": {
            "method": "chronological",
            "calibration_fraction": args.calibration_fraction,
            "heldout_fraction": 1.0 - args.calibration_fraction,
            "warning": "Use a different recording session for the final accuracy claim.",
        },
        "joint_optimization": {
            "success": bool(solution.success),
            "message": solution.message,
            "cost": float(solution.cost),
            "optimality": float(solution.optimality),
            "function_evaluations": int(solution.nfev),
            "loss": "soft_l1",
            "position_residual_scale_m": args.position_scale_m,
            "rotation_residual_scale_deg": args.rotation_scale_deg,
        },
        "single_side_initial_head_extrinsic_consistency": initial_head_consistency,
        "quality_acceptance": {
            "heldout_position_p95_mm_max": 30.0,
            "heldout_rotation_p95_deg_max": 5.0,
        },
        "source": {
            "session_dir": str(session),
            "sync_json": str(sync_path),
            "nokov_rigid_body_csv": str(nokov_pose_path),
            "sha256": {
                "sync_json": file_sha256(sync_path),
                "pico_head_poses_csv": file_sha256(session / "pico" / "pico_head_poses.csv"),
                "pico_tracker_poses_csv": file_sha256(session / "pico" / "pico_tracker_poses.csv"),
                "nokov_rigid_bodies_csv": file_sha256(nokov_pose_path),
            },
        },
    }
    write_json(output, report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Joint mount calibration: {output}")
    return 0 if quality_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
