#!/usr/bin/env python3
"""End-to-end synthetic synchronization, calibration and evaluation test."""

from __future__ import annotations

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import inverse_transform


def transform(translation, rotvec) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    result[:3, 3] = translation
    return result


def motion(time_s: float, side: str) -> tuple[np.ndarray, np.ndarray]:
    phase = 0.0 if side == "left" else 0.9
    head = transform(
        [0.04 * np.sin(0.31 * time_s), 0.03 * np.cos(0.23 * time_s), 1.6],
        [0.09 * np.sin(0.37 * time_s), 0.07 * np.cos(0.29 * time_s), 0.12 * np.sin(0.19 * time_s)],
    )
    relative = transform(
        [
            (0.34 if side == "left" else -0.34) + 0.16 * np.sin(0.43 * time_s + phase),
            0.22 * np.cos(0.61 * time_s + phase),
            -0.18 + 0.09 * np.sin(0.83 * time_s + phase),
        ],
        [
            0.65 * np.sin(0.47 * time_s + phase),
            0.48 * np.sin(0.73 * time_s + 0.3 + phase),
            0.55 * np.cos(0.37 * time_s + phase),
        ],
    )
    return head, head @ relative


def pose_values(matrix: np.ndarray) -> list[float]:
    return [
        *matrix[:3, 3].tolist(),
        *Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist(),
    ]


def write_pico(session: Path, duration_s: float = 18.0) -> None:
    output = session / "pico"
    output.mkdir(parents=True)
    fields_common = ["x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"]
    origin = 5_000_000_000_000
    host_origin = 9_000_000_000_000_000
    times = np.arange(0.0, duration_s, 1.0 / 90.0)
    with (output / "pico_head_poses.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=["head_timestamp_ns", "host_receive_perf_ns", "valid_numeric", *fields_common],
        )
        writer.writeheader()
        for value in times:
            head, _tracker = motion(value, "left")
            writer.writerow(dict(zip(
                ["head_timestamp_ns", "host_receive_perf_ns", "valid_numeric", *fields_common],
                [
                    origin + int(round(value * 1e9)),
                    host_origin + int(round((value + 0.02) * 1e9)),
                    1,
                    *pose_values(head),
                ],
            )))
    with (output / "pico_tracker_poses.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=[
                "motion_timestamp_ns", "host_receive_perf_ns", "tracker_serial",
                "valid_numeric", *fields_common,
            ],
        )
        writer.writeheader()
        for value in times:
            for side in ("left", "right"):
                _head, tracker = motion(value, side)
                writer.writerow(dict(zip(
                    [
                        "motion_timestamp_ns", "host_receive_perf_ns", "tracker_serial",
                        "valid_numeric", *fields_common,
                    ],
                    [
                        origin + int(round(value * 1e9)),
                        host_origin + int(round((value + 0.02) * 1e9)),
                        f"serial-{side}", 1, *pose_values(tracker),
                    ],
                )))


def write_nokov(session: Path, duration_s: float = 18.0, offset_s: float = 1.7) -> None:
    output = session / "nokov"
    output.mkdir(parents=True)
    fields = [
        "device_timestamp_raw", "receive_perf_ns", "rigid_body_name", "valid_numeric",
        "x_mm", "y_mm", "z_mm", "qx", "qy", "qz", "qw",
    ]
    host_origin = 9_000_000_000_000_000
    x_h = transform([0.07, -0.02, 0.045], [0.18, -0.12, 0.08])
    x_s = {
        "left": transform([-0.025, 0.018, 0.052], [-0.11, 0.17, 0.06]),
        "right": transform([0.031, -0.014, 0.049], [0.13, -0.09, -0.15]),
    }
    y = transform([1.1, -0.6, 0.25], [0.08, -0.03, 0.42])
    nokov_time = np.arange(0.0, duration_s + 2.0 * offset_s, 1.0 / 90.0)
    with (output / "nokov_rigid_bodies.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for relative_nokov in nokov_time:
            physical_time = relative_nokov - offset_s
            head, left = motion(physical_time, "left")
            _head, right = motion(physical_time, "right")
            bodies = {
                "pico_hmd": y @ head @ inverse_transform(x_h),
                "pico_tracker_left": y @ left @ inverse_transform(x_s["left"]),
                "pico_tracker_right": y @ right @ inverse_transform(x_s["right"]),
            }
            for name, matrix in bodies.items():
                values = pose_values(matrix)
                values[:3] = [value * 1000.0 for value in values[:3]]
                writer.writerow(dict(zip(
                    fields,
                    [
                        100_000 + int(round(relative_nokov * 1000.0)),
                        host_origin + int(round((physical_time + 0.06) * 1e9)),
                        name, 1, *values,
                    ],
                )))


def run(command: list[str]) -> None:
    result = subprocess.run(command, text=True, capture_output=True, check=False)
    if result.returncode:
        raise RuntimeError(
            f"command failed ({result.returncode}): {' '.join(command)}\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
        )


def main() -> int:
    tools = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory(prefix="pico-tracker-pipeline-") as directory:
        session = Path(directory) / "session"
        write_pico(session)
        write_nokov(session)
        run([
            sys.executable, str(tools / "synchronize_pico_nokov.py"),
            "--session-dir", str(session),
            "--pico-tracker-serial", "serial-left",
            "--nokov-head-rigid-body", "pico_hmd",
            "--nokov-tracker-rigid-body", "pico_tracker_left",
            "--nokov-time-scale", "0.001", "--max-offset-s", "3",
            "--min-overlap-s", "8", "--no-plot",
        ])
        sync = json.loads(
            (session / "synchronization" / "pico_nokov_sync.json").read_text()
        )
        assert abs(sync["time_mapping"]["b_s"] - 1.7) < 0.03
        run([
            sys.executable, str(tools / "synchronize_pico_nokov.py"),
            "--session-dir", str(session),
            "--pico-tracker-serial", "serial-left",
            "--nokov-head-rigid-body", "pico_hmd",
            "--nokov-tracker-rigid-body", "pico_tracker_left",
            "--nokov-time-scale", "0.001", "--max-offset-s", "3",
            "--min-overlap-s", "8", "--host-time-prior",
            "--output-dir", str(session / "synchronization_host_hybrid"),
            "--no-plot",
        ])
        hybrid_sync = json.loads(
            (session / "synchronization_host_hybrid" / "pico_nokov_sync.json").read_text()
        )
        assert hybrid_sync["status"] == "ok"
        assert abs(hybrid_sync["time_mapping"]["a"] - 1.0) < 1e-6
        assert abs(hybrid_sync["time_mapping"]["b_s"] - 1.7) < 0.03
        assert abs(hybrid_sync["host_time_prior"]["refined_residual_delay_ms"] - 40.0) < 15.0
        run([
            sys.executable, str(tools / "calibrate_pico_tracker_nokov.py"),
            "--session-dir", str(session), "--nokov-head-rigid-body", "pico_hmd",
            "--pair", "left,serial-left,pico_tracker_left",
            "--pair", "right,serial-right,pico_tracker_right",
        ])
        calibration = session / "calibration" / "pico_nokov_mount_extrinsics.json"
        world_frames = session / "calibration" / "real_nokov_world_frames.png"
        run([
            sys.executable, str(tools / "visualize_pico_nokov_extrinsics.py"),
            "--calibration-json", str(calibration),
            "--session-dir", str(session),
            "--nokov-frame-index", "0",
            "--output", str(world_frames),
        ])
        world_frames_report = json.loads(world_frames.with_suffix(".json").read_text())
        assert world_frames_report["mode"] == "nokov_world_snapshot"
        assert world_frames_report["nokov_frame"]["common_frame_count"] > 100
        run([
            sys.executable, str(tools / "evaluate_pico_tracker_nokov.py"),
            "--session-dir", str(session), "--calibration-json", str(calibration),
            "--no-plot", "--allow-same-session",
        ])
        summary = json.loads(
            (session / "evaluation" / "pico_tracker" / "summary.json").read_text()
        )
        assert summary["status"] == "pass"
        assert summary["pairs"]["left"]["relative_to_head"]["position_error_mm"]["p95"] < 1.0

        # The independent TCP reference stays fixed while prediction is changed
        # by 50 mm. Sharing the prediction transform on both sides would hide it.
        mount_record = json.loads(calibration.read_text())["pairs"]["left"]
        measured_f = transform([.15, .02, -.04], [0, 0, 0])
        measured_z = np.asarray(mount_record["T_Bs_Ts"]["matrix"]) @ measured_f
        tcp_reference = session / "calibration" / "synthetic_tcp_reference.json"
        tcp_reference.write_text(json.dumps({
            "schema": "tcp_tip_calibration_v1", "status": "complete", "synthetic_only": True,
            "source": {"session_dir": str(session)},
            "pairs": {"left": {
                "measurement": "full_pose", "pico_tracker_serial": "serial-left",
                "nokov_tracker_rigid_body": "pico_tracker_left",
                "T_tracker_tcp": {"matrix": measured_f.tolist()},
                "T_body_tcp": {"matrix": measured_z.tolist()},
            }},
        }))
        independent_output = session / "evaluation" / "independent_tcp"
        run([
            sys.executable, str(tools / "evaluate_pico_tracker_nokov.py"),
            "--session-dir", str(session), "--calibration-json", str(calibration),
            "--tcp-reference-json", str(tcp_reference),
            "--tcp-transform", "left,0.20,0.02,-0.04,1,0,0,0",
            "--max-p95-position-mm", "200", "--output-dir", str(independent_output),
            "--no-plot", "--allow-same-session",
        ])
        independent = json.loads((independent_output / "summary.json").read_text())
        assert 49 < independent["pairs"]["left"]["tcp"]["position_error_mm"]["mean"] < 51
        assert "independently measured T_body_tcp" in independent["pairs"]["left"]["tcp"]["truth_definition"]

        axis_mapping = session / "calibration" / "pico_nokov_world_axis_mapping.json"
        run([
            sys.executable, str(tools / "calibrate_pico_nokov_world_axes.py"),
            "--session-dir", str(session),
            "--pico-tracker-serial", "serial-left",
            "--nokov-head-rigid-body", "pico_hmd",
            "--nokov-reference-rigid-body", "pico_tracker_left",
            "--output-json", str(axis_mapping),
            "--output-plot", str(session / "calibration" / "world_axes.png"),
        ])
        run([
            sys.executable, str(tools / "evaluate_pico_tracker_incremental_nokov.py"),
            "--session-dir", str(session),
            "--axis-mapping-json", str(axis_mapping),
            "--pair", "left,serial-left,pico_tracker_left",
            "--pair", "right,serial-right,pico_tracker_right",
            "--max-p95-position-mm", "200",
            "--max-p95-rotation-deg", "5",
            "--no-plot",
        ])
        incremental = json.loads(
            (session / "evaluation" / "pico_tracker_incremental" / "summary.json").read_text()
        )
        assert incremental["schema"] == "pico_tracker_nokov_incremental_evaluation_v1"
        assert incremental["metric_threshold_status"] == "pass"
        assert incremental["pairs"]["left"]["rotation_increment_error_deg"]["p95"] < 1.0
        magnitude_output = session / "evaluation" / "pico_tracker_motion_magnitude"
        run([
            sys.executable, str(tools / "evaluate_pico_tracker_motion_magnitude_nokov.py"),
            "--session-dir", str(session),
            "--sync-json", str(session / "synchronization" / "pico_nokov_sync.json"),
            "--pair", "left,serial-left,pico_tracker_left",
            "--pair", "right,serial-right,pico_tracker_right",
            "--output-dir", str(magnitude_output),
            "--no-plot",
        ])
        magnitude = json.loads((magnitude_output / "summary.json").read_text())
        assert magnitude["schema"] == "pico_tracker_nokov_local_motion_magnitude_evaluation_v1"
        assert magnitude["source"]["axis_mapping_json"] is None
        assert magnitude["source"]["mount_extrinsic_json"] is None
        assert magnitude["pairs"]["left"]["from_initial_frame"][
            "rotation_angle_absolute_error_deg"
        ]["p95"] < 1.0
        interactive = magnitude_output / "initial_local_3d_interactive.html"
        run([
            sys.executable, str(tools / "render_pico_tracker_local_3d_interactive.py"),
            "--session-dir", str(session),
            "--sync-json", str(session / "synchronization" / "pico_nokov_sync.json"),
            "--pair", "left,serial-left,pico_tracker_left",
            "--pair", "right,serial-right,pico_tracker_right",
            "--output", str(interactive), "--sample-hz", "5",
        ])
        interactive_report = json.loads(interactive.with_suffix(".json").read_text())
        interactive_html = interactive.read_text(encoding="utf-8")
        assert interactive_report["self_contained_offline_html"] is True
        assert interactive_report["sample_count"] > 20
        assert "__DATA_JSON__" not in interactive_html
        assert "drag rotate, wheel zoom" in interactive_report["interaction"]
    print("PICO Tracker synthetic pipeline test: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
