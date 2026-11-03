#!/usr/bin/env python3
"""Create explicitly synthetic raw captures for exercising the TCP CLI."""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from calibrate_tcp_tip import template_config, write_json
from pico_tracker_validation_core import PICO_RAW_TO_FLU, inverse_transform


def transform(rotation, translation):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = rotation, translation
    return m


def make_example(root, full_pose=True, sides=("left", "right")):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=False)
    (root / "pico").mkdir()
    (root / "nokov").mkdir()
    rng = np.random.default_rng(104)
    config = template_config()
    config.update(synthetic_only=True,
                  tcp_definition="SYNTHETIC SOFTWARE TEST ONLY: closed-tip point, never hardware parameters",
                  axis_definition="SYNTHETIC +X/+Y guides", cad_same_tcp_definition=True)
    config["pairs"] = {s: config["pairs"][s] for s in sides}
    y = transform(Rotation.from_euler("xyz", [.2, -.3, .4]).as_matrix(), [.4, -.2, .3])
    g = np.eye(4)
    g[:3, :3] = PICO_RAW_TO_FLU
    marker_template = np.array([[0, 0, 0], [30, 0, 0], [0, 40, 0], [0, 0, 35], [20, 23, 17]])
    expected = {"synthetic_only": True, "Y": y.tolist(), "pairs": {}}
    pico, nokov, markers, events = [], [], [], []
    host_origin, device_origin = 7_000_000_000_000_000, 3_000_000_000_000
    elapsed, frame = 2., 0
    for s, side in enumerate(sides):
        x = transform(Rotation.from_euler("xyz", [.07, -.09, .05 + .04 * s]).as_matrix(), [.01, -.02, .015])
        f = transform(Rotation.from_euler("xyz", [-.4, .3, .2 + .2 * s]).as_matrix(), [.15, .02 + .01 * s, -.04])
        z = x @ f
        u, c = z[:3, 3], np.array([.4, .2, .7])
        cad = f.copy()
        cad[:3, 3] += [.006, -.004, .002]
        cad[:3, :3] = cad[:3, :3] @ Rotation.from_euler("z", 2, degrees=True).as_matrix()
        config["pairs"][side]["cad_T_tracker_tcp"] = cad.tolist()
        expected["pairs"][side] = {"X": x.tolist(), "F": f.tolist(), "Z": z.tolist()}

        def add(label, poses):
            nonlocal elapsed, frame
            begin = elapsed
            events.append({"event": "user_event", "perf_ns": host_origin + round(begin * 1e9), "note": label + "_start"})
            for index, n in enumerate(poses):
                t = begin + index * .02
                host = host_origin + round(t * 1e9)
                stamp = device_origin + round(t * 1e9)
                raw = g.T @ inverse_transform(y) @ n @ x @ g
                qraw = Rotation.from_matrix(raw[:3, :3]).as_quat()
                qn = Rotation.from_matrix(n[:3, :3]).as_quat()
                serial = config["pairs"][side]["serial"]
                pico.append({"sample_index": frame, "motion_timestamp_ns": stamp,
                             "host_receive_perf_ns": host, "tracker_serial": serial,
                             "tracker_side": side, "tracker_confidence": 1, "tracker_confidence_known": 1,
                             "valid_numeric": 1, "duplicate": 0, "stale": 0,
                             **dict(zip(("x_m", "y_m", "z_m"), raw[:3, 3])),
                             **dict(zip(("qx", "qy", "qz", "qw"), qraw))})
                body = config["pairs"][side]["rigid_body"]
                nokov.append({"frame_no": frame, "device_timestamp_raw": stamp // 1_000_000,
                              "receive_perf_ns": host, "rigid_body_name": body, "valid_numeric": 1,
                              **dict(zip(("x_mm", "y_mm", "z_mm"), n[:3, 3] * 1000)),
                              **dict(zip(("qx", "qy", "qz", "qw"), qn))})
                for k, local in enumerate(marker_template):
                    world = n[:3, :3] @ local + n[:3, 3] * 1000 + rng.normal(0, .002, 3)
                    markers.append({"frame_no": frame, "rigid_body_name": body, "marker_id": k + 1, "valid": 1,
                                    **dict(zip(("x_mm", "y_mm", "z_mm"), world))})
                frame += 1
            end = begin + (len(poses) - 1) * .02
            events.append({"event": "user_event", "perf_ns": host_origin + round(end * 1e9), "note": label + "_end"})
            elapsed = end + .8

        for role, count in (("pose", 8), ("check", 3)):
            for j in range(count):
                n = transform(Rotation.from_rotvec(rng.uniform(-.8, .8, 3)).as_matrix(), rng.uniform(-.3, .3, 3))
                add(f"{side}_mount_{role}{j + 1:03d}", [n] * 101)
        for role, count in (("pose", 12), ("check", 5)):
            for j in range(count):
                r = Rotation.from_rotvec(rng.uniform(-1.0, 1.0, 3)).as_matrix()
                n = transform(r, c - r @ u)
                add(f"{side}_pivot_{role}{j + 1:03d}", [n] * 101)
        if full_pose:
            for axis in "xy":
                for role in ("run", "check"):
                    r = Rotation.from_rotvec(rng.uniform(-.5, .5, 3)).as_matrix()
                    direction = r @ z[:3, "xyz".index(axis)]
                    run = [transform(r, np.array([.3, -.2, .5]) + a * direction) for a in np.linspace(0, .15, 101)]
                    add(f"{side}_axis_{axis}_{role}001", run)
    for path, rows in ((root / "pico/pico_tracker_poses.csv", pico),
                       (root / "nokov/nokov_rigid_bodies.csv", nokov),
                       (root / "nokov/nokov_rigid_body_markers.csv", markers),
                       (root / "nokov/events.csv", events)):
        with path.open("w", newline="", encoding="utf-8") as fp:
            writer = csv.DictWriter(fp, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    for folder in ("pico", "nokov"):
        write_json(root / folder / "capture_metadata.json", {"synthetic_only": True})
    write_json(root / "tcp_config.json", config)
    write_json(root / "expected_SYNTHETIC_ONLY.json", expected)
    return config, expected


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--position-only", action="store_true")
    args = p.parse_args()
    make_example(args.output_dir, not args.position_only)
    print(f"Synthetic example: {args.output_dir}; never use these parameters on hardware.")


if __name__ == "__main__":
    main()
