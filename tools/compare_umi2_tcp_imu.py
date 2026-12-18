#!/usr/bin/env python3
"""Paired TCP comparison with frozen head clock, geometry and hand trajectories."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from evaluate_umi2_nokov import load_tracking, score
from umi2_head import stable_head, fuse_head_rotations
from umi2_reference import HEAD, HANDS, load_bodies, load_imu, marker_registration, rigid, sample, sync_info


def read(path):
    return json.loads(path.read_text())


def midpoint(x, times):
    """Deviation from constant velocity, including real acceleration, in mm."""
    step = np.diff(times)
    weight = step[:-1]/(step[:-1]+step[1:])
    middle = x[:-2] + weight[:, None]*(x[2:]-x[:-2])
    values = np.linalg.norm(x[1:-1]-middle, axis=1)*1000
    values[(step[1:] > 55000) | (step[:-1] > 55000)] = np.nan
    return np.r_[np.nan, values, np.nan]


def metrics(rows):
    out = dict(total=len(rows))
    for method in ("optical", "fused"):
        report = {}
        for key in ("tcp_mm", "tag_mm", "rotation_deg", "midpoint_mm"):
            values = [row[method+"_"+key] for row in rows if row[method+"_"+key] is not None]
            if values:
                report[key] = dict(count=len(values), mean=float(np.mean(values)),
                                   median=float(np.median(values)), p95=float(np.percentile(values, 95)))
                if key == "tcp_mm":
                    report[key]["within_3mm"] = sum(float(x) <= 3 for x in values)
        out[method] = report
    return out


def compare(args):
    if args.output.exists() and any(args.output.iterdir()):
        raise ValueError("Choose a new or empty output folder for the paired comparison")
    fixed = read(args.calibration)
    if fixed["format"] != 1 or fixed["policy"] != dict(head_reference="stable", vector_clock=True):
        raise ValueError("Expected frozen stable_clock calibration")
    hands = read(args.extrinsics)["hands"]
    tracks = {s: load_tracking(args.tracking, s, args.exposure_offset_us, "filtered") for s in HANDS}
    stamps, exposure = tracks["left"][:2]
    if any(not np.array_equal(x, y) for x, y in zip(tracks["right"][:2], (stamps, exposure))):
        raise ValueError("Both hands must share camera and exposure times")
    head_rows = []
    bodies, templates = load_bodies(args.nokov, head_rows=head_rows)
    imu = load_imu(args.ego, stamps)
    clock = sync_info(args, bodies[HEAD], stamps, vector=True, imu=imu)
    if (clock["take"] != args.ego.name or
            not np.isclose(clock["cam_to_imu_ms"], imu[2]["timeshift_cam_imu"]*1000, atol=1e-6, rtol=0)):
        raise ValueError("EGO recording or IMU time calibration differs from the fixed clock")
    bodies[HEAD], audit = stable_head(head_rows, fixed["templates_mm"][HEAD])
    optical = sample(bodies, exposure, clock)
    mount = rigid(fixed["head_from_cam"])
    fused, fusion_info = fuse_head_rotations(optical[HEAD], exposure, imu, mount)
    reference = {"optical": optical[HEAD], "fused": fused}
    camera_world = {k: np.linalg.inv(v @ mount) for k, v in reference.items()}
    payload = dict(timestamp_us=stamps, exposure_timestamp_us=exposure,
                   world_from_head_optical=optical[HEAD], world_from_head_fused=fused, head_from_cam=mount)
    training = fixed["training"]
    report = dict(take=clock["take"], fusion=fusion_info, head_fit=audit, sides={},
                  overlaps_training=bool(training["first_us"] <= stamps[-1] and training["last_us"] >= stamps[0]),
                  inputs={k: str(v.resolve()) for k, v in vars(args).items() if isinstance(v, Path)},
                  sha256={k: hashlib.sha256(getattr(args, k).read_bytes()).hexdigest()
                          for k in ("calibration", "clock", "extrinsics")})
    records = []
    for side, name in HANDS.items():
        _, _, status, visual, tag = tracks[side]
        model, hand = hands[side], fixed["hands"][side]
        if tag != model["reference_tag_id"] or tag != hand["reference_tag_id"]:
            raise ValueError(f"Incorrect TCP or calibration reference on {side}")
        offset = rigid(model["tags"][str(tag)]["tag_from_tcp"])
        registration, marker_info = marker_registration(fixed["templates_mm"][name], templates[name])
        # Keep the actual SDK origin separate from the calibrated, cross-take body frame.
        body_from_tag = registration @ rigid(hand["body_from_tag"])
        payload[side+"_world_from_body"] = optical[name]
        payload[side+"_body_from_tag"] = body_from_tag
        payload[side+"_tag_from_tcp"] = offset
        payload[side+"_visual_tag"] = visual
        visual_tcp = visual @ offset
        payload[side+"_visual"] = visual_tcp
        rows = [dict(side=side, frame=i, timestamp_us=int(t), exposure_timestamp_us=int(exposure[i]),
                     status=str(status[i])) for i, t in enumerate(stamps)]
        for key, pose in camera_world.items():
            body_ref = pose @ optical[name]
            tag_ref = body_ref @ body_from_tag
            payload[side+"_"+key+"_body"] = body_ref
            payload[side+"_"+key+"_tag"] = tag_ref
            tcp_ref = tag_ref @ offset
            payload[side+"_"+key] = tcp_ref
            samples = score(side, stamps, exposure, status, visual_tcp, tcp_ref)
            tag_diff = 1000*np.linalg.norm(visual[:, :3, 3]-tag_ref[:, :3, 3], axis=1)
            deviations = midpoint(tcp_ref[:, :3, 3], exposure)
            for i, (row, item) in enumerate(zip(rows, samples)):
                row[key+"_tcp_mm"] = item["position_mm"]
                row[key+"_rotation_deg"] = item["rotation_deg"]
                row[key+"_tag_mm"] = float(tag_diff[i]) if item["position_mm"] is not None else None
                row[key+"_midpoint_mm"] = float(deviations[i]) if np.isfinite(deviations[i]) else None
        if any((r["optical_tcp_mm"] is None) != (r["fused_tcp_mm"] is None) for r in rows):
            raise ValueError("Reference coverage changed")
        report["sides"][side] = metrics(rows)
        report["sides"][side].update(reference_tag_id=tag, marker_registration=marker_info,
                                     body_from_tag=body_from_tag.tolist(), tag_from_tcp=offset.tolist())
        records.extend(rows)
    report["combined"] = metrics(records)
    args.output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output/"tcp_poses.npz", **payload)
    with (args.output/"comparison.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)
    (args.output/"summary.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    return report, records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ("tracking", "ego", "nokov", "extrinsics", "calibration", "clock", "output"):
        parser.add_argument("--"+option, type=Path, required=True)
    parser.add_argument("--exposure-offset-us", type=int)
    summary, _ = compare(parser.parse_args())
    print(json.dumps(summary["combined"], indent=2))
