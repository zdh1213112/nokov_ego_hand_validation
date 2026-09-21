#!/usr/bin/env python3
"""Capture raw PICO headset and Motion Tracker packets with device timestamps.

This recorder reads the XenseVR binding directly. It intentionally does not use
LeRobot episode observations, because validation requires device timestamps and
the unmodified PICO coordinate convention.
"""

from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import math
from pathlib import Path
import sys
import time
from types import ModuleType
from typing import Any


HEAD_FIELDS = (
    "sample_index", "head_timestamp_ns", "host_receive_perf_ns", "host_receive_unix_ns",
    "valid_numeric", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
)
TRACKER_FIELDS = (
    "sample_index", "motion_timestamp_ns", "host_receive_perf_ns", "host_receive_unix_ns",
    "tracker_index", "tracker_serial", "selected", "valid_numeric",
    "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
    "vx_m_s", "vy_m_s", "vz_m_s", "wx_rad_s", "wy_rad_s", "wz_rad_s",
    "ax_m_s2", "ay_m_s2", "az_m_s2", "alphax_rad_s2", "alphay_rad_s2", "alphaz_rad_s2",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument(
        "--xense-project", type=Path, default=Path("/home/zdh/xense-taccap-lerobot"),
        help="xense-taccap-lerobot checkout containing pico4/xrt_session.py",
    )
    parser.add_argument(
        "--tracker", action="append", default=[], metavar="SERIAL",
        help="expected Tracker serial; repeat for left/right; default records every reported Tracker",
    )
    parser.add_argument("--duration", type=float, default=0.0, help="seconds; 0 means Ctrl+C")
    parser.add_argument("--start-delay", type=float, default=0.0)
    parser.add_argument("--poll-hz", type=float, default=180.0)
    parser.add_argument("--discovery-timeout", type=float, default=15.0)
    parser.add_argument("--list-only", action="store_true", help="print reported serials and exit")
    parser.add_argument("--overwrite", action="store_true")
    return parser.parse_args()


def decode_serial(value: Any) -> str:
    if isinstance(value, bytes):
        return value.split(b"\0", 1)[0].decode("utf-8", errors="replace")
    return str(value).split("\0", 1)[0]


def numeric_pose_valid(values: list[float] | tuple[float, ...]) -> bool:
    if len(values) != 7 or not all(math.isfinite(float(value)) for value in values):
        return False
    position = values[:3]
    quaternion = values[3:]
    norm = math.sqrt(sum(float(value) ** 2 for value in quaternion))
    return (
        max(abs(float(value)) for value in position) < 10_000.0
        and max(abs(float(value)) for value in quaternion) <= 2.0
        and 0.5 < norm < 1.5
    )


def load_xrt_session(project: Path) -> ModuleType:
    source = (
        project.resolve() / "src" / "lerobot" / "teleoperators" / "pico4"
        / "xrt_session.py"
    )
    if not source.is_file():
        raise RuntimeError(f"xrt_session.py not found: {source}")
    name = "_pico_validation_xrt_session"
    spec = importlib.util.spec_from_file_location(name, source)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load Python module from {source}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def stable_motion_snapshot(xrt: ModuleType, retries: int = 6) -> dict[str, Any] | None:
    """Return one coherent Motion packet, preferring the native atomic getter."""
    atomic_getter = getattr(xrt, "get_motion_tracker_snapshot", None)
    if callable(atomic_getter):
        try:
            packet = atomic_getter()
            timestamp = int(packet["timestamp_ns"])
            poses = [list(value) for value in packet["poses"]]
            velocities = [list(value) for value in packet["velocities"]]
            accelerations = [list(value) for value in packet["accelerations"]]
            serials = [decode_serial(value) for value in packet["serials"]]
            count = min(int(packet["count"]), len(poses), len(serials))
        except (KeyError, TypeError, ValueError):
            return None
        if timestamp <= 0:
            return None
        return {
            "timestamp_ns": timestamp,
            "count": count,
            "poses": poses,
            "velocities": velocities,
            "accelerations": accelerations,
            "serials": serials,
        }

    # Compatibility path for an installed binding built before the atomic API.
    for _attempt in range(retries):
        before = int(xrt.get_motion_timestamp_ns())
        count = int(xrt.num_motion_data_available())
        poses = [list(value) for value in xrt.get_motion_tracker_pose()]
        velocities = [list(value) for value in xrt.get_motion_tracker_velocity()]
        accelerations = [list(value) for value in xrt.get_motion_tracker_acceleration()]
        serials = [decode_serial(value) for value in xrt.get_motion_tracker_serial_numbers()]
        after = int(xrt.get_motion_timestamp_ns())
        if before == after and after > 0:
            count = min(count, len(poses), len(serials))
            return {
                "timestamp_ns": after,
                "count": count,
                "poses": poses,
                "velocities": velocities,
                "accelerations": accelerations,
                "serials": serials,
            }
    return None


def stable_head_snapshot(xrt: ModuleType, retries: int = 4) -> tuple[int, list[float]] | None:
    """Best-effort stable read; the current native binding has separate mutexes."""
    for _attempt in range(retries):
        before = int(xrt.get_time_stamp_ns())
        pose = [float(value) for value in xrt.get_headset_pose()]
        after = int(xrt.get_time_stamp_ns())
        if before == after and after > 0:
            return after, pose
    return None


def write_events(path: Path, rows: list[dict[str, Any]]) -> None:
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=("event", "perf_ns", "unix_ns", "note")
        )
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    args = parse_args()
    if min(args.duration, args.start_delay, args.discovery_timeout) < 0 or args.poll_hz <= 0:
        print("[FAIL] durations must be non-negative and --poll-hz must be positive", file=sys.stderr)
        return 2
    selected = list(dict.fromkeys(args.tracker))
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    paths = {
        "head": output / "pico_head_poses.csv",
        "trackers": output / "pico_tracker_poses.csv",
        "events": output / "events.csv",
        "metadata": output / "capture_metadata.json",
    }
    existing = [path for path in paths.values() if path.is_file() and path.stat().st_size]
    if existing and not args.overwrite and not args.list_only:
        print("[FAIL] PICO outputs already exist; use a new session or --overwrite:", file=sys.stderr)
        for path in existing:
            print(f"  {path}", file=sys.stderr)
        return 2

    try:
        session = load_xrt_session(args.xense_project)
        xrt, initialized = session.acquire("PICO/NOKOV ground-truth capture")
    except Exception as exc:
        print(f"[FAIL] cannot initialize XenseVR SDK: {exc}", file=sys.stderr)
        return 2

    head_count = 0
    motion_packet_count = 0
    tracker_row_count = 0
    inconsistent_snapshots = 0
    inconsistent_head_snapshots = 0
    duplicate_head_polls = 0
    duplicate_motion_polls = 0
    missing_tracker_rows = 0
    observed_serials: set[str] = set()
    events: list[dict[str, Any]] = []
    try:
        print("XenseVR SDK initialized" if initialized else "Reusing XenseVR SDK session")
        discovery_deadline = time.monotonic() + args.discovery_timeout
        discovered: list[str] = []
        while time.monotonic() <= discovery_deadline:
            try:
                discovered = [
                    decode_serial(value) for value in xrt.get_motion_tracker_serial_numbers()
                ][: int(xrt.num_motion_data_available())]
            except Exception:
                discovered = []
            if discovered and (not selected or set(selected).issubset(discovered)):
                break
            time.sleep(0.05)
        if selected and not set(selected).issubset(discovered):
            missing = sorted(set(selected).difference(discovered))
            print(
                f"[FAIL] expected Tracker serials not discovered: {missing}; found={discovered}",
                file=sys.stderr,
            )
            return 2
        if not discovered:
            print("[FAIL] no PICO Motion Tracker was discovered", file=sys.stderr)
            return 2
        print(f"Discovered Tracker serials: {discovered}")
        if args.list_only:
            return 0
        if args.start_delay:
            print(f"Waiting {args.start_delay:.1f} seconds before capture...")
            time.sleep(args.start_delay)

        with (
            paths["head"].open("w", encoding="utf-8-sig", newline="") as head_stream,
            paths["trackers"].open("w", encoding="utf-8-sig", newline="") as tracker_stream,
        ):
            head_writer = csv.DictWriter(head_stream, fieldnames=HEAD_FIELDS)
            tracker_writer = csv.DictWriter(tracker_stream, fieldnames=TRACKER_FIELDS)
            head_writer.writeheader()
            tracker_writer.writeheader()
            started_perf_ns = time.perf_counter_ns()
            started_unix_ns = time.time_ns()
            events.append({
                "event": "capture_started", "perf_ns": started_perf_ns,
                "unix_ns": started_unix_ns, "note": "",
            })
            deadline = time.monotonic() + args.duration if args.duration > 0 else None
            previous_head_timestamp = -1
            previous_motion_timestamp = -1
            interval = 1.0 / args.poll_hz
            print(f"Recording raw PICO poses to: {output}")
            print("Press Ctrl+C to stop.")
            try:
                while deadline is None or time.monotonic() < deadline:
                    loop_started = time.perf_counter()
                    host_perf_ns = time.perf_counter_ns()
                    host_unix_ns = time.time_ns()
                    head_snapshot = stable_head_snapshot(xrt)
                    head_timestamp = head_snapshot[0] if head_snapshot is not None else -1
                    if head_snapshot is not None and head_timestamp != previous_head_timestamp:
                        pose = head_snapshot[1]
                        head_writer.writerow({
                            "sample_index": head_count,
                            "head_timestamp_ns": head_timestamp,
                            "host_receive_perf_ns": host_perf_ns,
                            "host_receive_unix_ns": host_unix_ns,
                            "valid_numeric": int(numeric_pose_valid(pose)),
                            **dict(zip(("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"), pose)),
                        })
                        head_count += 1
                        previous_head_timestamp = head_timestamp
                    elif head_timestamp > 0:
                        duplicate_head_polls += 1
                    else:
                        inconsistent_head_snapshots += 1

                    snapshot = stable_motion_snapshot(xrt)
                    if snapshot is None:
                        inconsistent_snapshots += 1
                    elif snapshot["timestamp_ns"] != previous_motion_timestamp:
                        for index in range(snapshot["count"]):
                            serial = snapshot["serials"][index]
                            observed_serials.add(serial)
                            if selected and serial not in selected:
                                continue
                            pose = [float(value) for value in snapshot["poses"][index]]
                            velocity = (
                                [float(value) for value in snapshot["velocities"][index]]
                                if index < len(snapshot["velocities"]) else [float("nan")] * 6
                            )
                            acceleration = (
                                [float(value) for value in snapshot["accelerations"][index]]
                                if index < len(snapshot["accelerations"]) else [float("nan")] * 6
                            )
                            tracker_writer.writerow({
                                "sample_index": motion_packet_count,
                                "motion_timestamp_ns": snapshot["timestamp_ns"],
                                "host_receive_perf_ns": host_perf_ns,
                                "host_receive_unix_ns": host_unix_ns,
                                "tracker_index": index,
                                "tracker_serial": serial,
                                "selected": int(not selected or serial in selected),
                                "valid_numeric": int(numeric_pose_valid(pose)),
                                **dict(zip(("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"), pose)),
                                **dict(zip(("vx_m_s", "vy_m_s", "vz_m_s", "wx_rad_s", "wy_rad_s", "wz_rad_s"), velocity)),
                                **dict(zip(("ax_m_s2", "ay_m_s2", "az_m_s2", "alphax_rad_s2", "alphay_rad_s2", "alphaz_rad_s2"), acceleration)),
                            })
                            tracker_row_count += 1
                        present = set(snapshot["serials"][:snapshot["count"]])
                        for serial in sorted(set(selected).difference(present)):
                            tracker_writer.writerow({
                                "sample_index": motion_packet_count,
                                "motion_timestamp_ns": snapshot["timestamp_ns"],
                                "host_receive_perf_ns": host_perf_ns,
                                "host_receive_unix_ns": host_unix_ns,
                                "tracker_index": -1,
                                "tracker_serial": serial,
                                "selected": 1,
                                "valid_numeric": 0,
                                **{
                                    field: "" for field in TRACKER_FIELDS
                                    if field not in {
                                        "sample_index", "motion_timestamp_ns",
                                        "host_receive_perf_ns", "host_receive_unix_ns",
                                        "tracker_index", "tracker_serial", "selected",
                                        "valid_numeric",
                                    }
                                },
                            })
                            tracker_row_count += 1
                            missing_tracker_rows += 1
                        motion_packet_count += 1
                        previous_motion_timestamp = snapshot["timestamp_ns"]
                    elif snapshot is not None:
                        duplicate_motion_polls += 1
                    if (motion_packet_count % 100) == 0:
                        head_stream.flush()
                        tracker_stream.flush()
                    remaining = interval - (time.perf_counter() - loop_started)
                    if remaining > 0:
                        time.sleep(remaining)
            except KeyboardInterrupt:
                events.append({
                    "event": "stop_requested", "perf_ns": time.perf_counter_ns(),
                    "unix_ns": time.time_ns(), "note": "KeyboardInterrupt",
                })
            ended_perf_ns = time.perf_counter_ns()
            ended_unix_ns = time.time_ns()
            events.append({
                "event": "capture_completed", "perf_ns": ended_perf_ns,
                "unix_ns": ended_unix_ns, "note": "",
            })
        write_events(paths["events"], events)
        missing_selected = sorted(set(selected).difference(observed_serials))
        metadata = {
            "schema": "pico_raw_tracking_capture_v1",
            "status": (
                "complete" if head_count >= 10 and motion_packet_count >= 10 and not missing_selected
                else "completed_with_warnings"
            ),
            "coordinate_frame": "PICO_raw_P0",
            "axis_convention": {"x": "right", "y": "up", "z": "toward_user"},
            "origin": "headset pose when the Unity VR application starts",
            "pose_format": "x_m,y_m,z_m,qx,qy,qz,qw",
            "timestamps": {
                "head_timestamp_ns": "XenseVR get_time_stamp_ns; timestamp-triggered best-effort headset snapshot",
                "motion_timestamp_ns": (
                    "Motion.timeStampNs when positive, otherwise the enclosing PICO state packet timeStampNs; "
                    "native atomic Motion snapshot"
                ),
                "host_receive_perf_ns": "local CLOCK_MONOTONIC-family diagnostic timestamp",
                "host_receive_unix_ns": "local wall-clock diagnostic timestamp",
            },
            "selected_tracker_serials": selected or "all",
            "discovered_tracker_serials": discovered,
            "observed_tracker_serials": sorted(observed_serials),
            "missing_selected_tracker_serials": missing_selected,
            "rows": {
                "head": head_count,
                "motion_packets": motion_packet_count,
                "tracker": tracker_row_count,
            },
            "inconsistent_motion_snapshot_retries_exhausted": inconsistent_snapshots,
            "inconsistent_head_snapshot_retries_exhausted": inconsistent_head_snapshots,
            "duplicate_polls_not_written": {
                "head": duplicate_head_polls,
                "motion": duplicate_motion_polls,
            },
            "selected_tracker_missing_frame_rows": missing_tracker_rows,
            "started_unix_ns": started_unix_ns,
            "ended_unix_ns": ended_unix_ns,
            "duration_s": (ended_perf_ns - started_perf_ns) * 1e-9,
            "xense_project": str(args.xense_project.resolve()),
            "files": {
                "head": paths["head"].name,
                "trackers": paths["trackers"].name,
                "events": paths["events"].name,
            },
        }
        paths["metadata"].write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        print(json.dumps(metadata, ensure_ascii=False, indent=2))
        if head_count < 10 or motion_packet_count < 10 or missing_selected:
            print("[FAIL] insufficient valid PICO packets; inspect capture_metadata.json", file=sys.stderr)
            return 2
        print(f"PICO capture complete: {output}")
        return 0
    finally:
        session.release()


if __name__ == "__main__":
    raise SystemExit(main())
