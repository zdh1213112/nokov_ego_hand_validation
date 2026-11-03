#!/usr/bin/env python3
"""Evaluate PICO Tracker poses against NOKOV without re-fitting mount extrinsics."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
from pico_tracker_validation_core import (
    average_transforms,
    build_aligned_pair,
    inverse_transform,
    metric_summary,
    pose_errors,
    relative_transforms,
    se3_record,
    transform_from_record,
    write_json,
)
from scipy.spatial.transform import Rotation


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--calibration-json", type=Path, required=True)
    parser.add_argument("--sync-json", type=Path)
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--world-alignment-duration-s", type=float, default=3.0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument(
        "--tcp-transform", action="append", default=[],
        metavar="NAME,TX,TY,TZ,QW,QX,QY,QZ",
        help="optional T_Tracker_TCP from ee_transform.py; repeat per pair name",
    )
    parser.add_argument(
        "--tcp-reference-json", type=Path,
        help="independent result.json from calibrate_tcp_tip.py; use measured T_body_tcp as truth, "
             "and measured T_tracker_tcp as prediction unless --tcp-transform overrides it",
    )
    parser.add_argument("--max-p95-position-mm", type=float, default=30.0)
    parser.add_argument("--max-p95-rotation-deg", type=float, default=5.0)
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument(
        "--allow-needs-review-calibration", action="store_true",
        help="diagnostic only: evaluate a calibration whose status is not ok",
    )
    parser.add_argument(
        "--allow-needs-review-sync", action="store_true",
        help="diagnostic only: evaluate a synchronization whose status is not ok",
    )
    parser.add_argument(
        "--allow-same-session", action="store_true",
        help="diagnostic only: allow evaluating the session used for calibration",
    )
    return parser.parse_args()


def parse_tcp_transforms(values: list[str]) -> dict[str, np.ndarray]:
    result: dict[str, np.ndarray] = {}
    for value in values:
        parts = [part.strip() for part in value.split(",")]
        if len(parts) != 8:
            raise RuntimeError(
                f"invalid --tcp-transform {value!r}; expected NAME,TX,TY,TZ,QW,QX,QY,QZ"
            )
        name = parts[0]
        numbers = np.asarray([float(part) for part in parts[1:]], dtype=np.float64)
        if name in result or not np.isfinite(numbers).all():
            raise RuntimeError(f"duplicate or non-finite TCP transform for {name!r}")
        qw, qx, qy, qz = numbers[3:7]
        norm = float(np.linalg.norm([qx, qy, qz, qw]))
        if not 0.5 < norm < 1.5:
            raise RuntimeError(f"invalid TCP quaternion for {name!r}")
        matrix = np.eye(4, dtype=np.float64)
        matrix[:3, :3] = Rotation.from_quat(
            np.asarray([qx, qy, qz, qw]) / norm
        ).as_matrix()
        matrix[:3, 3] = numbers[:3]
        result[name] = matrix
    return result


def load_tcp_reference(path, calibration, session, allow_review=False, allow_same_session=False):
    """Keep an independently measured body->TCP reference separate from prediction."""
    from tcp_pivot_core import matrix

    ref = json.loads(path.read_text(encoding="utf-8-sig"))
    if ref.get("schema") != "tcp_tip_calibration_v1":
        raise RuntimeError("unsupported independent TCP reference schema")
    if ref.get("status") != "complete" and not allow_review:
        raise RuntimeError("TCP reference needs review; inspect it or use --allow-needs-review-calibration")
    if Path(ref["source"]["session_dir"]).resolve() == session and not allow_same_session:
        raise RuntimeError("TCP evaluation must use a different session from TCP fitting; use --allow-same-session for diagnostics")
    truth, predicted = {}, {}
    for name, rec in ref["pairs"].items():
        if name not in calibration["pairs"]:
            raise RuntimeError(f"TCP reference pair {name!r} is absent from the evaluation mount")
        mount = calibration["pairs"][name]
        for key in ("pico_tracker_serial", "nokov_tracker_rigid_body"):
            if rec[key] != mount[key]:
                raise RuntimeError(f"TCP reference identity mismatch: {name}.{key}")
        if rec.get("measurement") != "full_pose":
            raise RuntimeError(f"{name}: independent 6DoF evaluation requires a full_pose TCP reference")
        truth[name] = matrix(rec["T_body_tcp"]["matrix"])
        predicted[name] = matrix(rec["T_tracker_tcp"]["matrix"])
    if not truth:
        raise RuntimeError("independent TCP reference contains no pairs")
    return truth, predicted


def append_metric_rows(
    path: Path,
    rows_by_pair: dict[str, dict[str, Any]],
) -> None:
    fields = (
        "pair", "pico_timestamp_ns", "pico_relative_s", "nokov_target_relative_s",
        "interpolation_gap_ms", "relative_position_error_mm", "relative_rotation_error_deg",
        "world_position_error_mm", "world_rotation_error_deg",
        "tcp_position_error_mm", "tcp_rotation_error_deg",
        "pico_world_x_m", "pico_world_y_m", "pico_world_z_m",
        "nokov_world_x_m", "nokov_world_y_m", "nokov_world_z_m",
        "pico_tcp_x_m", "pico_tcp_y_m", "pico_tcp_z_m",
        "nokov_tcp_x_m", "nokov_tcp_y_m", "nokov_tcp_z_m",
    )
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for name, values in rows_by_pair.items():
            data = values["data"]
            for index in range(len(data.pico_relative_s)):
                writer.writerow({
                    "pair": name,
                    "pico_timestamp_ns": int(data.pico_timestamps_ns[index]),
                    "pico_relative_s": f"{data.pico_relative_s[index]:.9f}",
                    "nokov_target_relative_s": f"{data.nokov_target_relative_s[index]:.9f}",
                    "interpolation_gap_ms": f"{data.maximum_bracket_gap_s[index] * 1000.0:.6f}",
                    "relative_position_error_mm": f"{values['relative_position'][index] * 1000.0:.6f}",
                    "relative_rotation_error_deg": f"{np.degrees(values['relative_rotation'][index]):.6f}",
                    "world_position_error_mm": f"{values['world_position'][index] * 1000.0:.6f}",
                    "world_rotation_error_deg": f"{np.degrees(values['world_rotation'][index]):.6f}",
                    "tcp_position_error_mm": (
                        f"{values['tcp_position'][index] * 1000.0:.6f}"
                        if values["tcp_position"] is not None else ""
                    ),
                    "tcp_rotation_error_deg": (
                        f"{np.degrees(values['tcp_rotation'][index]):.6f}"
                        if values["tcp_rotation"] is not None else ""
                    ),
                    "pico_world_x_m": f"{values['world_predicted'][index, 0, 3]:.9f}",
                    "pico_world_y_m": f"{values['world_predicted'][index, 1, 3]:.9f}",
                    "pico_world_z_m": f"{values['world_predicted'][index, 2, 3]:.9f}",
                    "nokov_world_x_m": f"{values['world_truth'][index, 0, 3]:.9f}",
                    "nokov_world_y_m": f"{values['world_truth'][index, 1, 3]:.9f}",
                    "nokov_world_z_m": f"{values['world_truth'][index, 2, 3]:.9f}",
                    "pico_tcp_x_m": (
                        f"{values['tcp_predicted'][index, 0, 3]:.9f}"
                        if values["tcp_predicted"] is not None else ""
                    ),
                    "pico_tcp_y_m": (
                        f"{values['tcp_predicted'][index, 1, 3]:.9f}"
                        if values["tcp_predicted"] is not None else ""
                    ),
                    "pico_tcp_z_m": (
                        f"{values['tcp_predicted'][index, 2, 3]:.9f}"
                        if values["tcp_predicted"] is not None else ""
                    ),
                    "nokov_tcp_x_m": (
                        f"{values['tcp_truth'][index, 0, 3]:.9f}"
                        if values["tcp_truth"] is not None else ""
                    ),
                    "nokov_tcp_y_m": (
                        f"{values['tcp_truth'][index, 1, 3]:.9f}"
                        if values["tcp_truth"] is not None else ""
                    ),
                    "nokov_tcp_z_m": (
                        f"{values['tcp_truth'][index, 2, 3]:.9f}"
                        if values["tcp_truth"] is not None else ""
                    ),
                })


def save_plots(output: Path, rows_by_pair: dict[str, dict[str, Any]]) -> None:
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:  # pragma: no cover - environment dependent
        raise RuntimeError("matplotlib is required unless --no-plot is used") from exc
    figure, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=False)
    for name, values in rows_by_pair.items():
        time_s = values["data"].pico_relative_s
        time_s = time_s - time_s[0]
        axes[0].plot(time_s, values["relative_position"] * 1000.0, label=f"{name} relative")
        axes[0].plot(time_s, values["world_position"] * 1000.0, alpha=0.65, label=f"{name} world")
        axes[1].plot(time_s, np.degrees(values["relative_rotation"]), label=f"{name} relative")
        axes[1].plot(time_s, np.degrees(values["world_rotation"]), alpha=0.65, label=f"{name} world")
    axes[0].set_ylabel("position error (mm)")
    axes[1].set_ylabel("rotation error (deg)")
    axes[1].set_xlabel("time from pair start (s)")
    for axis in axes:
        axis.grid(alpha=0.3)
        axis.legend(ncol=2)
    figure.tight_layout()
    figure.savefig(output / "pico_tracker_errors.png", dpi=150)
    plt.close(figure)

    figure = plt.figure(figsize=(11, 8))
    axis = figure.add_subplot(111, projection="3d")
    for name, values in rows_by_pair.items():
        predicted = values["world_predicted"][:, :3, 3]
        truth = values["world_truth"][:, :3, 3]
        axis.plot(*predicted.T, label=f"{name} PICO")
        axis.plot(*truth.T, linestyle="--", label=f"{name} NOKOV")
    axis.set_xlabel("NOKOV X (m)")
    axis.set_ylabel("NOKOV Y (m)")
    axis.set_zlabel("NOKOV Z (m)")
    axis.legend()
    figure.tight_layout()
    figure.savefig(output / "pico_tracker_world_trajectories.png", dpi=150)
    plt.close(figure)

    tcp_rows = {
        name: values for name, values in rows_by_pair.items()
        if values["tcp_position"] is not None
    }
    if not tcp_rows:
        return
    figure, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=False)
    for name, values in tcp_rows.items():
        time_s = values["data"].pico_relative_s
        time_s = time_s - time_s[0]
        axes[0].plot(time_s, values["tcp_position"] * 1000.0, label=f"{name} TCP")
        axes[1].plot(time_s, np.degrees(values["tcp_rotation"]), label=f"{name} TCP")
    axes[0].set_ylabel("TCP position error (mm)")
    axes[1].set_ylabel("TCP rotation error (deg)")
    axes[1].set_xlabel("time from pair start (s)")
    for axis in axes:
        axis.grid(alpha=0.3)
        axis.legend()
    figure.tight_layout()
    figure.savefig(output / "taccap_tcp_errors.png", dpi=150)
    plt.close(figure)

    figure = plt.figure(figsize=(11, 8))
    axis = figure.add_subplot(111, projection="3d")
    for name, values in tcp_rows.items():
        predicted = values["tcp_predicted"][:, :3, 3]
        truth = values["tcp_truth"][:, :3, 3]
        axis.plot(*predicted.T, label=f"{name} TacCap TCP")
        axis.plot(*truth.T, linestyle="--", label=f"{name} NOKOV-derived TCP")
    axis.set_xlabel("NOKOV X (m)")
    axis.set_ylabel("NOKOV Y (m)")
    axis.set_zlabel("NOKOV Z (m)")
    axis.legend()
    figure.tight_layout()
    figure.savefig(output / "taccap_tcp_world_trajectories.png", dpi=150)
    plt.close(figure)


def main() -> int:
    args = parse_args()
    if min(
        args.world_alignment_duration_s, args.max_interpolation_gap_s,
        args.max_p95_position_mm, args.max_p95_rotation_deg,
    ) <= 0:
        print("[FAIL] durations, gaps and thresholds must be positive", file=sys.stderr)
        return 2
    try:
        tcp = parse_tcp_transforms(args.tcp_transform)
        calibration = json.loads(args.calibration_json.resolve().read_text(encoding="utf-8-sig"))
        if calibration.get("schema") != "pico_nokov_joint_mount_extrinsics_v1":
            raise RuntimeError("unsupported calibration JSON schema")
        if calibration.get("status") != "ok" and not args.allow_needs_review_calibration:
            raise RuntimeError(
                "calibration status is not ok; use --allow-needs-review-calibration "
                "for diagnostics only"
            )
        session = args.session_dir.resolve()
        tcp_reference = {}
        if args.tcp_reference_json:
            tcp_reference, measured_tcp = load_tcp_reference(
                args.tcp_reference_json, calibration, session,
                args.allow_needs_review_calibration, args.allow_same_session,
            )
            if set(tcp) - set(tcp_reference):
                raise RuntimeError("every --tcp-transform pair needs an independent reference when --tcp-reference-json is used")
            tcp = {**measured_tcp, **tcp}
        calibration_session = Path(calibration["source"]["session_dir"]).resolve()
        if session == calibration_session and not args.allow_same_session:
            raise RuntimeError(
                "formal evaluation must use a different session from calibration; "
                "use --allow-same-session for synthetic or diagnostic runs only"
            )
        sync_path = (args.sync_json or session / "synchronization" / "pico_nokov_sync.json").resolve()
        sync = json.loads(sync_path.read_text(encoding="utf-8-sig"))
        if sync.get("status") != "ok" and not args.allow_needs_review_sync:
            raise RuntimeError(
                "evaluation synchronization status is not ok; inspect it or use "
                "--allow-needs-review-sync for diagnostics only"
            )
        output = (args.output_dir or session / "evaluation" / "pico_tracker").resolve()
        output.mkdir(parents=True, exist_ok=True)
        x_h = transform_from_record(calibration["T_BH_H"])
        datasets: dict[str, dict[str, Any]] = {}
        world_samples: list[np.ndarray] = []
        for name, record in calibration["pairs"].items():
            data = build_aligned_pair(
                session, sync, record["pico_tracker_serial"],
                calibration["nokov_head_rigid_body"], record["nokov_tracker_rigid_body"],
                args.max_interpolation_gap_s,
                nokov_pose_csv=args.nokov_rigid_body_csv,
            )
            x_s = transform_from_record(record["T_Bs_Ts"])
            elapsed = data.pico_relative_s - data.pico_relative_s[0]
            alignment = elapsed <= args.world_alignment_duration_s
            if int(np.count_nonzero(alignment)) < 10:
                raise RuntimeError(f"too few world-alignment rows for pair {name!r}")
            world_samples.extend(
                data.nokov_head_rigid[alignment] @ x_h[None]
                @ inverse_transform(data.pico_head[alignment])
            )
            datasets[name] = {"data": data, "x_s": x_s}
        y_nokov_from_pico = average_transforms(np.asarray(world_samples))

        for name, item in datasets.items():
            data = item["data"]
            x_s = item["x_s"]
            predicted_relative = relative_transforms(data.pico_head, data.pico_tracker)
            truth_relative = inverse_transform(
                data.nokov_head_rigid @ x_h[None]
            ) @ (data.nokov_tracker_rigid @ x_s[None])
            relative_position, relative_rotation = pose_errors(
                truth_relative, predicted_relative
            )
            world_predicted = y_nokov_from_pico[None] @ data.pico_tracker
            world_truth = data.nokov_tracker_rigid @ x_s[None]
            world_position, world_rotation = pose_errors(world_truth, world_predicted)
            tcp_position = None
            tcp_rotation = None
            tcp_predicted = None
            tcp_truth = None
            if name in tcp:
                tcp_truth = (data.nokov_tracker_rigid @ tcp_reference[name][None]
                             if name in tcp_reference else world_truth @ tcp[name][None])
                tcp_predicted = world_predicted @ tcp[name][None]
                tcp_position, tcp_rotation = pose_errors(tcp_truth, tcp_predicted)
            item.update({
                "relative_position": relative_position,
                "relative_rotation": relative_rotation,
                "world_position": world_position,
                "world_rotation": world_rotation,
                "tcp_position": tcp_position,
                "tcp_rotation": tcp_rotation,
                "tcp_predicted": tcp_predicted,
                "tcp_truth": tcp_truth,
                "world_predicted": world_predicted,
                "world_truth": world_truth,
            })
    except Exception as exc:  # noqa: BLE001 - CLI must turn malformed external files into a reportable failure
        print(f"[FAIL] evaluation failed: {exc}", file=sys.stderr)
        return 2

    metrics_path = output / "pico_tracker_frame_metrics.csv"
    append_metric_rows(metrics_path, datasets)
    if not args.no_plot:
        try:
            save_plots(output, datasets)
        except RuntimeError as exc:
            print(f"[FAIL] {exc}", file=sys.stderr)
            return 2

    pair_reports: dict[str, Any] = {}
    quality_flags: list[bool] = []
    for name, item in datasets.items():
        relative_position = metric_summary(item["relative_position"], 1000.0)
        relative_rotation = metric_summary(item["relative_rotation"], 180.0 / np.pi)
        world_position = metric_summary(item["world_position"], 1000.0)
        world_rotation = metric_summary(item["world_rotation"], 180.0 / np.pi)
        tcp_position = (
            metric_summary(item["tcp_position"], 1000.0)
            if item["tcp_position"] is not None else None
        )
        tcp_rotation = (
            metric_summary(item["tcp_rotation"], 180.0 / np.pi)
            if item["tcp_rotation"] is not None else None
        )
        pair_ok = bool(
            relative_position["p95"] <= args.max_p95_position_mm
            and relative_rotation["p95"] <= args.max_p95_rotation_deg
            and (tcp_position is None or tcp_position["p95"] <= args.max_p95_position_mm)
            and (tcp_rotation is None or tcp_rotation["p95"] <= args.max_p95_rotation_deg)
        )
        quality_flags.append(pair_ok)
        pair_reports[name] = {
            "status": "pass" if pair_ok else "fail",
            "pico_tracker_serial": calibration["pairs"][name]["pico_tracker_serial"],
            "nokov_tracker_rigid_body": calibration["pairs"][name]["nokov_tracker_rigid_body"],
            "relative_to_head": {
                "position_error_mm": relative_position,
                "rotation_error_deg": relative_rotation,
            },
            "fixed_nokov_world": {
                "position_error_mm": world_position,
                "rotation_error_deg": world_rotation,
            },
            "tcp": (
                {
                    "T_tracker_tcp": se3_record(tcp[name]),
                    "position_error_mm": tcp_position,
                    "rotation_error_deg": tcp_rotation,
                    "truth_definition": (
                        "Raw NOKOV rigid-body pose composed with independently measured T_body_tcp"
                        if name in tcp_reference else
                        "NOKOV rigid-body pose composed with the calibrated rigid-to-Tracker "
                        "extrinsic and the same configured Tracker-to-TCP CAD transform"
                    ),
                    "limitation": (
                        "Independent TCP geometry; quality, time synchronization and unchanged rigid-body definition still apply."
                        if name in tcp_reference else
                        "Validates the runtime TCP trajectory assuming Tracker-to-TCP is correct; "
                        "it does not independently validate that shared CAD transform."
                    ),
                    "independent_reference_json": str(args.tcp_reference_json.resolve()) if name in tcp_reference else None,
                }
                if name in tcp else None
            ),
        }
    passed = bool(quality_flags and all(quality_flags))
    report = {
        "schema": "pico_tracker_nokov_evaluation_v1",
        "status": "pass" if passed else "fail",
        "important": (
            "Mount extrinsics were loaded unchanged. Only one constant PICO-world to "
            "NOKOV-world transform was estimated from the initial interval and then frozen."
        ),
        "T_nokov_world_from_pico_world": se3_record(y_nokov_from_pico),
        "world_alignment_duration_s": args.world_alignment_duration_s,
        "acceptance": {
            "relative_position_p95_mm_max": args.max_p95_position_mm,
            "relative_rotation_p95_deg_max": args.max_p95_rotation_deg,
            "tcp_position_p95_mm_max_when_present": args.max_p95_position_mm,
            "tcp_rotation_p95_deg_max_when_present": args.max_p95_rotation_deg,
        },
        "pairs": pair_reports,
        "source": {
            "evaluation_session": str(session),
            "calibration_json": str(args.calibration_json.resolve()),
            "sync_json": str(sync_path),
            "nokov_rigid_body_csv": str(
                args.nokov_rigid_body_csv.resolve()
                if args.nokov_rigid_body_csv is not None
                else session / "nokov" / "nokov_rigid_bodies.csv"
            ),
        },
        "files": {
            "frame_metrics": metrics_path.name,
            "error_plot": None if args.no_plot else "pico_tracker_errors.png",
            "trajectory_plot": None if args.no_plot else "pico_tracker_world_trajectories.png",
            "tcp_error_plot": (
                "taccap_tcp_errors.png" if tcp and not args.no_plot else None
            ),
            "tcp_trajectory_plot": (
                "taccap_tcp_world_trajectories.png" if tcp and not args.no_plot else None
            ),
        },
    }
    report_path = output / "summary.json"
    write_json(report_path, report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Evaluation summary: {report_path}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
