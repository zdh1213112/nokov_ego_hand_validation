#!/usr/bin/env python3
"""Check that a PICO/NOKOV Tracker validation session contains usable raw data."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys

from pico_tracker_validation_core import load_nokov_pose_csv, load_pico_pose_csv


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--tracker", action="append", required=True)
    parser.add_argument("--rigid-body", action="append", required=True)
    parser.add_argument(
        "--nokov-time-field", default="device_timestamp_raw",
        choices=("device_timestamp_raw", "receive_perf_ns", "receive_unix_ns"),
    )
    return parser.parse_args()


def raw_timestamp_stats(
    path: Path, timestamp_field: str, identity_field: str | None = None
) -> dict[str, dict[str, int]]:
    grouped: dict[str, list[int]] = {}
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {timestamp_field}
        if identity_field:
            required.add(identity_field)
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise RuntimeError(f"{path} is missing timestamp fields: {sorted(missing)}")
        for row in reader:
            identity = row.get(identity_field, "") if identity_field else "all"
            try:
                timestamp = int(float(row[timestamp_field]))
            except (TypeError, ValueError):
                continue
            grouped.setdefault(identity, []).append(timestamp)
    return {
        identity: {
            "rows_with_timestamp": len(values),
            "duplicate_steps": sum(
                current == previous for previous, current in zip(values, values[1:])
            ),
            "backward_steps": sum(
                current < previous for previous, current in zip(values, values[1:])
            ),
        }
        for identity, values in grouped.items()
    }


def main() -> int:
    args = parse_args()
    session = args.session_dir.resolve()
    failures: list[str] = []
    report: dict[str, object] = {"session_dir": str(session), "pico": {}, "nokov": {}}
    pico_head_path = session / "pico" / "pico_head_poses.csv"
    pico_tracker_path = session / "pico" / "pico_tracker_poses.csv"
    nokov_path = session / "nokov" / "nokov_rigid_bodies.csv"
    try:
        head = load_pico_pose_csv(pico_head_path)
        report["pico"]["head_rows"] = len(head.timestamps)  # type: ignore[index]
        head_stats = raw_timestamp_stats(
            pico_head_path, "head_timestamp_ns"
        )["all"]
        report["pico"]["head_timestamp_order"] = head_stats  # type: ignore[index]
        if head_stats["duplicate_steps"] or head_stats["backward_steps"]:
            failures.append(f"non-increasing PICO headset timestamps: {head_stats}")
    except Exception as exc:
        failures.append(str(exc))
    for serial in args.tracker:
        try:
            poses = load_pico_pose_csv(pico_tracker_path, serial)
            report["pico"][serial] = {  # type: ignore[index]
                "rows": len(poses.timestamps),
                "duration_s": float((poses.timestamps[-1] - poses.timestamps[0]) * 1e-9),
            }
        except Exception as exc:
            failures.append(str(exc))
    for body in args.rigid_body:
        try:
            poses = load_nokov_pose_csv(nokov_path, body, args.nokov_time_field)
            report["nokov"][body] = {"rows": len(poses.timestamps)}  # type: ignore[index]
        except Exception as exc:
            failures.append(str(exc))

    try:
        tracker_timestamp_stats = raw_timestamp_stats(
            pico_tracker_path, "motion_timestamp_ns", "tracker_serial"
        )
        for serial in args.tracker:
            stats = tracker_timestamp_stats.get(serial, {})
            report["pico"][serial]["timestamp_order"] = stats  # type: ignore[index]
            if stats.get("duplicate_steps", 0) or stats.get("backward_steps", 0):
                failures.append(f"non-increasing PICO timestamps for Tracker {serial!r}: {stats}")
    except Exception as exc:
        failures.append(str(exc))
    try:
        nokov_timestamp_stats = raw_timestamp_stats(
            nokov_path, args.nokov_time_field, "rigid_body_name"
        )
        for body in args.rigid_body:
            stats = nokov_timestamp_stats.get(body, {})
            report["nokov"][body]["timestamp_order"] = stats  # type: ignore[index]
            if stats.get("duplicate_steps", 0) or stats.get("backward_steps", 0):
                failures.append(f"non-increasing NOKOV timestamps for body {body!r}: {stats}")
    except Exception as exc:
        failures.append(str(exc))

    for metadata_path in (
        session / "pico" / "capture_metadata.json",
        session / "nokov" / "capture_metadata.json",
    ):
        if not metadata_path.is_file():
            failures.append(f"missing capture metadata: {metadata_path}")
            continue
        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8-sig"))
            if metadata_path.parent.name == "pico":
                if int(metadata.get("selected_tracker_missing_frame_rows", 0)):
                    failures.append("PICO capture contains selected Tracker missing-frame rows")
            elif int(metadata.get("queue_dropped_frames", 0)):
                failures.append("NOKOV capture queue_dropped_frames is non-zero")
        except (OSError, json.JSONDecodeError) as exc:
            failures.append(f"invalid metadata {metadata_path}: {exc}")
    report["status"] = "ok" if not failures else "fail"
    report["failures"] = failures
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if failures:
        for failure in failures:
            print(f"[FAIL] {failure}", file=sys.stderr)
        return 2
    print("PICO/NOKOV raw session: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
