#!/usr/bin/env python3
"""Estimate and visualize the PICO-FLU to NOKOV world-axis rotation.

The estimate uses synchronized PICO-head and NOKOV-head-rigid spatial
rotation increments.  For a motion interval i->j,

    A_N = T_N_B(j) inv(T_N_B(i))
    B_P = T_P_H(j) inv(T_P_H(i))

and the constant world-axis rotation Q satisfies

    R(A_N) Q = Q R(B_P).

The fixed NOKOV-rigid-to-PICO-head mount rotation cancels from these spatial
increments.  Tracker poses are loaded only to supply the exact synchronized
sampling timeline used by the existing validation pipeline; their pose values
do not enter the rotation estimate.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
from scipy.spatial.transform import Rotation

from calibrate_ego_vio_nokov import solve_x
from pico_tracker_validation_core import (
    AlignedPair,
    build_aligned_pair,
    inverse_transform,
    se3_record,
    write_json,
)


AXIS_COLORS = ("#d62728", "#2ca02c", "#1f77b4")
AXIS_NAMES = ("X", "Y", "Z")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--sync-json", type=Path)
    parser.add_argument("--pico-tracker-serial", required=True)
    parser.add_argument("--nokov-head-rigid-body", default="pico_hmd")
    parser.add_argument("--nokov-reference-rigid-body", default="pico_tracker_left")
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument("--output-json", type=Path)
    parser.add_argument("--output-plot", type=Path)
    parser.add_argument("--calibration-fraction", type=float, default=0.7)
    parser.add_argument("--pair-stride", type=int, default=5)
    parser.add_argument("--min-pair-rotation-deg", type=float, default=3.0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--validation-session-dir", type=Path)
    parser.add_argument("--validation-sync-json", type=Path)
    parser.add_argument("--validation-nokov-rigid-body-csv", type=Path)
    parser.add_argument(
        "--allow-needs-review-sync",
        action="store_true",
        help="continue when a synchronization report is marked needs_review",
    )
    parser.add_argument("--dpi", type=int, default=170)
    return parser.parse_args()


def spatial_motion_pairs(
    data: AlignedPair,
    selection: np.ndarray,
    stride: int,
    minimum_rotation_rad: float,
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    indices = np.flatnonzero(selection)
    if len(indices) < 30:
        raise RuntimeError(f"only {len(indices)} selected aligned poses")
    begin, end = int(indices[0]), int(indices[-1]) + 1
    nokov_motions: list[np.ndarray] = []
    pico_motions: list[np.ndarray] = []
    time_s = data.pico_relative_s
    for lag_s in (0.25, 0.5, 1.0, 2.0, 4.0):
        for index in range(begin, end, stride):
            other = int(np.searchsorted(time_s, time_s[index] + lag_s, side="left"))
            if other >= end:
                continue
            nokov_motion = (
                data.nokov_head_rigid[other]
                @ inverse_transform(data.nokov_head_rigid[index])
            )
            pico_motion = data.pico_head[other] @ inverse_transform(data.pico_head[index])
            angle = Rotation.from_matrix(nokov_motion[:3, :3]).magnitude()
            if angle < minimum_rotation_rad:
                continue
            nokov_motions.append(nokov_motion)
            pico_motions.append(pico_motion)
    if len(nokov_motions) < 20:
        raise RuntimeError(
            f"only {len(nokov_motions)} sufficiently rotated head-motion pairs; "
            "record rotations about multiple axes"
        )
    return nokov_motions, pico_motions


def rotation_closure_errors_deg(
    nokov_motions: list[np.ndarray],
    pico_motions: list[np.ndarray],
    q_nokov_from_pico: np.ndarray,
) -> np.ndarray:
    errors = []
    for nokov_motion, pico_motion in zip(nokov_motions, pico_motions, strict=True):
        predicted = (
            q_nokov_from_pico
            @ pico_motion[:3, :3]
            @ q_nokov_from_pico.T
        )
        delta = nokov_motion[:3, :3].T @ predicted
        errors.append(np.degrees(Rotation.from_matrix(delta).magnitude()))
    return np.asarray(errors, dtype=np.float64)


def error_summary(values: np.ndarray) -> dict[str, float | int]:
    values = np.asarray(values, dtype=np.float64)
    return {
        "count": int(len(values)),
        "mean_deg": float(np.mean(values)),
        "median_deg": float(np.median(values)),
        "rms_deg": float(np.sqrt(np.mean(values**2))),
        "p95_deg": float(np.percentile(values, 95)),
        "max_deg": float(np.max(values)),
    }


def rotation_difference_deg(first: np.ndarray, second: np.ndarray) -> float:
    return float(
        np.degrees(Rotation.from_matrix(first.T @ second).magnitude())
    )


def load_aligned(
    args: argparse.Namespace, session: Path, sync: Path | None,
    nokov_pose_csv: Path | None,
) -> tuple[AlignedPair, dict[str, Any]]:
    sync_path = sync or session / "synchronization" / "pico_nokov_sync.json"
    payload = json.loads(sync_path.resolve().read_text(encoding="utf-8-sig"))
    if payload.get("status") != "ok" and not args.allow_needs_review_sync:
        raise RuntimeError(f"synchronization status is not ok: {sync_path}")
    return (
        build_aligned_pair(
            session.resolve(),
            payload,
            args.pico_tracker_serial,
            args.nokov_head_rigid_body,
            args.nokov_reference_rigid_body,
            args.max_interpolation_gap_s,
            nokov_pose_csv=nokov_pose_csv,
        ),
        payload,
    )


def independent_validation(
    data: AlignedPair, q_nokov_from_pico: np.ndarray
) -> dict[str, Any]:
    nokov_increment = (
        data.nokov_head_rigid
        @ inverse_transform(data.nokov_head_rigid[0])[None]
    )
    pico_increment = data.pico_head @ inverse_transform(data.pico_head[0])[None]
    predicted_rotation = (
        q_nokov_from_pico[None]
        @ pico_increment[:, :3, :3]
        @ q_nokov_from_pico.T[None]
    )
    delta = (
        np.swapaxes(nokov_increment[:, :3, :3], 1, 2)
        @ predicted_rotation
    )
    return error_summary(
        np.degrees(Rotation.from_matrix(delta).magnitude())
    )


def draw_axes(axis: Any, q_nokov_from_pico: np.ndarray) -> None:
    origin = np.zeros(3, dtype=np.float64)
    for index, (name, color) in enumerate(zip(AXIS_NAMES, AXIS_COLORS, strict=True)):
        nokov_end = np.eye(3)[:, index]
        pico_end = q_nokov_from_pico[:, index]
        axis.plot(*np.vstack([origin, nokov_end]).T, color=color, linewidth=4.0)
        axis.scatter(*nokov_end, color=color, marker="^", s=45, depthshade=False)
        axis.text(*(1.08 * nokov_end), f"N+{name}", color=color, fontweight="bold")
        axis.plot(
            *np.vstack([origin, pico_end]).T,
            color=color,
            linewidth=2.8,
            linestyle="--",
        )
        axis.scatter(*pico_end, color=color, marker="s", s=34, depthshade=False)
        axis.text(*(1.08 * pico_end), f"P+{name}", color=color)
    axis.scatter(0.0, 0.0, 0.0, color="black", s=32, depthshade=False)
    axis.set_xlim(-1.15, 1.15)
    axis.set_ylim(-1.15, 1.15)
    axis.set_zlim(-1.15, 1.15)
    axis.set_box_aspect((1.0, 1.0, 1.0))
    axis.set_xlabel("NOKOV X")
    axis.set_ylabel("NOKOV Y")
    axis.set_zlabel("NOKOV Z")
    axis.set_title("World-axis directions\nPICO FLU axes expressed in NOKOV coordinates")
    axis.view_init(elev=24, azim=-55)


def save_plot(path: Path, report: dict[str, Any], dpi: int) -> None:
    q = np.asarray(report["Q_nokov_from_pico"]["matrix"], dtype=np.float64)
    fit = report["fit_rotation_closure"]
    split = report["split_stability"]["Q_difference_deg"]
    validation = report.get("independent_validation")
    figure = plt.figure(figsize=(15.5, 6.4))
    axis_3d = figure.add_subplot(1, 2, 1, projection="3d")
    draw_axes(axis_3d, q)

    info = figure.add_subplot(1, 2, 2)
    info.axis("off")
    axis_angles = np.degrees(np.arccos(np.clip(np.diag(q), -1.0, 1.0)))
    quaternion = report["Q_nokov_from_pico"]["quaternion_xyzw"]
    matrix_text = "\n".join(
        "[ " + "  ".join(f"{value:+.6f}" for value in row) + " ]" for row in q
    )
    lines = [
        "Q maps PICO FLU world vectors into NOKOV world:",
        "v_N = Q_N<-P v_P",
        "",
        "Q_N<-P =",
        matrix_text,
        "",
        "quaternion xyzw = [" + ", ".join(f"{value:+.6f}" for value in quaternion) + "]",
        f"frame rotation angle = {report['Q_nokov_from_pico']['rotation_angle_deg']:.3f} deg",
        "",
        "Corresponding-axis separation:",
        f"P+X vs N+X: {axis_angles[0]:.3f} deg",
        f"P+Y vs N+Y: {axis_angles[1]:.3f} deg",
        f"P+Z vs N+Z: {axis_angles[2]:.3f} deg",
        "",
        "Estimation diagnostics (_005 head motion):",
        f"fit pairs: {fit['count']}",
        f"closure median / P95: {fit['median_deg']:.3f} / {fit['p95_deg']:.3f} deg",
        f"first-half vs second-half Q: {split:.3f} deg",
    ]
    if validation is not None:
        lines.extend([
            "",
            "Independent cumulative validation (_006 head motion):",
            f"rotation error median / P95: "
            f"{validation['median_deg']:.3f} / {validation['p95_deg']:.3f} deg",
        ])
    info.text(
        0.02, 0.98, "\n".join(lines), va="top", ha="left",
        family="monospace", fontsize=10.5, linespacing=1.32,
    )
    info.text(
        0.02, 0.025,
        "Origins are intentionally overlaid: this figure visualizes axis direction only.\n"
        "Solid arrows: NOKOV world. Dashed arrows: PICO FLU world expressed in NOKOV.",
        va="bottom", ha="left", fontsize=9, color="0.3",
    )
    legend = [
        Line2D([0], [0], color="black", linewidth=4, label="NOKOV world axes"),
        Line2D([0], [0], color="black", linewidth=2.8, linestyle="--", label="PICO FLU axes"),
    ]
    figure.legend(handles=legend, loc="lower center", ncol=2)
    figure.suptitle(
        "PICO FLU -> NOKOV world-axis rotation estimated from head-motion increments",
        fontsize=14,
    )
    figure.subplots_adjust(left=0.04, right=0.98, bottom=0.12, top=0.88, wspace=0.05)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=dpi)
    plt.close(figure)


def main() -> int:
    args = parse_args()
    if not (
        0.2 <= args.calibration_fraction <= 0.9
        and args.pair_stride > 0
        and args.min_pair_rotation_deg > 0
        and args.max_interpolation_gap_s > 0
        and args.dpi > 0
    ):
        print("[FAIL] invalid fraction, stride, angle, interpolation gap or dpi", file=sys.stderr)
        return 2
    session = args.session_dir.resolve()
    output_json = (
        args.output_json
        or session / "calibration" / "pico_nokov_world_axis_mapping.json"
    ).resolve()
    output_plot = (
        args.output_plot
        or session / "calibration" / "pico_nokov_world_axis_mapping.png"
    ).resolve()
    try:
        data, sync_payload = load_aligned(
            args, session, args.sync_json, args.nokov_rigid_body_csv
        )
        time_s = data.pico_relative_s
        boundary = float(time_s[0]) + args.calibration_fraction * float(
            time_s[-1] - time_s[0]
        )
        calibration = time_s <= boundary
        motions_n, motions_p = spatial_motion_pairs(
            data,
            calibration,
            args.pair_stride,
            np.deg2rad(args.min_pair_rotation_deg),
        )
        solution, _ = solve_x(motions_n, motions_p)
        q = solution[:3, :3]
        fit_errors = rotation_closure_errors_deg(motions_n, motions_p, q)

        selected_time = time_s[calibration]
        midpoint = 0.5 * (float(selected_time[0]) + float(selected_time[-1]))
        split_q = []
        split_reports = []
        for label, mask in (
            ("first_half", calibration & (time_s <= midpoint)),
            ("second_half", calibration & (time_s > midpoint)),
        ):
            split_n, split_p = spatial_motion_pairs(
                data,
                mask,
                args.pair_stride,
                np.deg2rad(args.min_pair_rotation_deg),
            )
            split_solution, _ = solve_x(split_n, split_p)
            split_q.append(split_solution[:3, :3])
            split_reports.append({
                "name": label,
                "quaternion_xyzw": Rotation.from_matrix(split_q[-1]).as_quat().tolist(),
                "closure": error_summary(
                    rotation_closure_errors_deg(split_n, split_p, split_q[-1])
                ),
            })

        validation = None
        if args.validation_session_dir is not None:
            validation_data, validation_sync_payload = load_aligned(
                args,
                args.validation_session_dir.resolve(),
                args.validation_sync_json,
                args.validation_nokov_rigid_body_csv,
            )
            validation = independent_validation(validation_data, q)
            validation["session_dir"] = str(args.validation_session_dir.resolve())
            validation["sync_status"] = validation_sync_payload.get("status", "unknown")

        q_transform = np.eye(4, dtype=np.float64)
        q_transform[:3, :3] = q
        record = se3_record(q_transform)
        report: dict[str, Any] = {
            "schema": "pico_nokov_world_axis_mapping_v1",
            "status": "ok" if sync_payload.get("status") == "ok" else "needs_review",
            "important": (
                "This is an estimated axis rotation, not an exact theoretical constant. "
                "It maps PICO FLU world vectors into NOKOV world coordinates and contains "
                "no world-origin translation or Tracker mount extrinsic."
            ),
            "equation": "v_N = Q_nokov_from_pico * v_P",
            "method": "AX=XB on synchronized PICO-head/NOKOV-head spatial rotation increments",
            "Q_nokov_from_pico": {
                "matrix": q.tolist(),
                "quaternion_xyzw": record["quaternion_xyzw"],
                "rotation_angle_deg": float(np.degrees(Rotation.from_matrix(q).magnitude())),
            },
            "fit_rotation_closure": error_summary(fit_errors),
            "split_stability": {
                "split_time_pico_relative_s": midpoint,
                "Q_difference_deg": rotation_difference_deg(split_q[0], split_q[1]),
                "solutions": split_reports,
            },
            "independent_validation": validation,
            "source": {
                "session_dir": str(session),
                "sync_json": str(
                    (args.sync_json or session / "synchronization" / "pico_nokov_sync.json").resolve()
                ),
                "sync_status": sync_payload.get("status", "unknown"),
                "pico_head_csv": str((session / "pico" / "pico_head_poses.csv").resolve()),
                "nokov_rigid_bodies_csv": str(
                    (session / "nokov" / "nokov_rigid_bodies.csv").resolve()
                ),
                "nokov_head_rigid_body": args.nokov_head_rigid_body,
                "tracker_serial_used_only_as_sampling_timeline": args.pico_tracker_serial,
                "calibration_fraction": args.calibration_fraction,
                "motion_pair_count": len(motions_n),
            },
            "visualization": str(output_plot),
        }
        write_json(output_json, report)
        plt.switch_backend("Agg")
        save_plot(output_plot, report, args.dpi)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] world-axis calibration failed: {exc}", file=sys.stderr)
        return 2
    print(json.dumps({
        "output_json": str(output_json),
        "output_plot": str(output_plot),
        "Q_nokov_from_pico": report["Q_nokov_from_pico"],
        "fit_rotation_closure": report["fit_rotation_closure"],
        "split_Q_difference_deg": report["split_stability"]["Q_difference_deg"],
        "independent_validation": report["independent_validation"],
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
