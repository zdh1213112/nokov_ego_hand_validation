#!/usr/bin/env python3
"""Calibrate or score UMI2 in cam_0 against independent Nokov head and gripper poses."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from umi2_reference import HEAD, HANDS, load_bodies, marker_registration, matrix, rigid, sample, sync_info


def load_tracking(path, side, offset_us, stream):
    with np.load(path/side/"global_poses.npz", allow_pickle=False) as data:
        t = data["timestamp_us"].astype(np.int64)
        if len(t) < 2 or np.any(np.diff(t) <= 0):
            raise ValueError("Expected increasing microsecond timestamps")
        if "exposure_timestamp_us" in data:
            exposure = data["exposure_timestamp_us"].astype(np.int64)
            if offset_us is not None and not np.array_equal(exposure, t+offset_us):
                raise ValueError("Requested exposure offset conflicts with recorded exposure")
        elif offset_us is None:
            raise ValueError("No exposure timestamps. Specify the calibrated --exposure-offset-us")
        else:
            exposure = t+offset_us
        status = data["status"].astype(str)
        poses = data["T_cam0_global_"+stream]
        tag = int(data["reference_tag_id"].item())
    return validate_track(side, t, exposure, status, poses, tag)


def validate_track(side, t, exposure, status, poses, tag):
    if (exposure.shape != t.shape or np.any(np.diff(exposure) <= 0) or status.shape != t.shape
            or poses.shape != (len(t), 4, 4)
            or not np.isin(status, ["measured", "flow_only", "interpolated", "lost"]).all()):
        raise ValueError(f"Invalid trajectory for {side}")
    observed = poses[status != "lost"]
    rot = observed[:, :3, :3]
    if (not np.isfinite(observed).all() or not np.allclose(observed[:, 3], [0., 0., 0., 1.])
            or not np.allclose(rot.transpose(0, 2, 1) @ rot, np.eye(3), atol=1.e-5)
            or np.any(np.linalg.det(rot) < 0)):
        raise ValueError(f"Invalid visual poses for {side}")
    return t, exposure, status, poses, tag


def calibration_ids(path, stamps, status, head_from_body):
    with path.open(newline="") as f:
        rows = list(csv.DictReader(f))
    if (not np.array_equal(stamps, [int(r["timestamp_us"]) for r in rows])
            or not np.array_equal(status, [r["status"] for r in rows])):
        raise ValueError("Calibration CSV and NPZ differ")
    strong = np.array([r["status"] == "measured" and r.get("pose_source", "original") == "original"
                       and int(r["n_views"]) >= 3 and int(r["n_valid_tags"]) >= 2
                       and float(r["source_rms_px"]) < 1.5 for r in rows])
    ids = np.flatnonzero(strong & np.isfinite(head_from_body).all(axis=(1, 2)))[::3]
    if len(ids) < 30:
        raise ValueError("Insufficient clear multi-tag frames for calibration")
    return ids


def fit_head(chunks):
    """Solve head_from_cam @ visual = head_from_body @ body_from_tag on calibration frames."""
    rng = np.random.default_rng(42)
    # Pairwise rotation differences cancel each side's unknown hand mount.
    pairs = []
    for body, visual in chunks:
        i, j = rng.integers(len(body), size=(2, 4000))
        a, b = [Rotation.from_matrix(m[i, :3, :3] @ m[j, :3, :3].transpose(0, 2, 1)).as_rotvec()
                for m in (body, visual)]
        keep = (np.linalg.norm(b, axis=1) > .15) & (np.maximum(np.linalg.norm(a, axis=1),
                                                             np.linalg.norm(b, axis=1)) < 3.)
        pairs.append(np.column_stack((a[keep], b[keep])))
    pairs = np.vstack(pairs)
    a, b = pairs[:, :3], pairs[:, 3:]
    if len(a) < 30 or np.linalg.matrix_rank(b, tol=.01) < 2:
        raise ValueError("Rotate the grippers about multiple axes for calibration")
    rotation = Rotation.align_vectors(a, b)[0]
    for _ in range(3):
        errors = np.linalg.norm(a-rotation.apply(b), axis=1)
        keep = errors <= np.percentile(errors, 75)
        rotation = Rotation.align_vectors(a[keep], b[keep])[0]
    initial = [*rotation.as_rotvec(), 0., 0., 0.]
    for body, visual in chunks:
        mount = body[:, :3, :3].transpose(0, 2, 1) @ rotation.as_matrix() @ visual[:, :3, :3]
        initial.extend([*Rotation.from_matrix(mount).mean().as_rotvec(), 0., 0., 0.])

    def matrices(x):
        return [matrix(Rotation.from_rotvec(v[:3]), v[3:]) for v in np.reshape(x, (-1, 6))]

    def residual(x):
        head, *mounts = matrices(x)
        terms = []
        for mount, (body, visual) in zip(mounts, chunks):
            predicted, target = head @ visual, body @ mount
            diff = target[:, :3, :3].transpose(0, 2, 1) @ predicted[:, :3, :3]
            terms.append(np.column_stack(((predicted[:, :3, 3]-target[:, :3, 3])/.005,
                                          Rotation.from_matrix(diff).as_rotvec()/np.deg2rad(3))))
        return np.vstack(terms).ravel()

    fit = least_squares(residual, initial, loss="soft_l1", max_nfev=100)
    if not fit.success or np.linalg.matrix_rank(fit.jac) != len(initial):
        raise ValueError("Could not determine all mounts from this motion")
    return matrices(fit.x)[0], float(np.linalg.cond(fit.jac))


def fit_hand(ids, poses, camera_from_body):
    mounts = np.linalg.inv(camera_from_body[ids]) @ poses[ids]
    rotations = Rotation.from_matrix(mounts[:, :3, :3])
    center = rotations.mean()
    for _ in range(8):
        delta = (center.inv()*rotations).as_rotvec()
        weights = 1/np.maximum(np.deg2rad(.05), np.linalg.norm(delta, axis=1))
        center = center*Rotation.from_rotvec(np.average(delta, axis=0, weights=weights))
    mount = matrix(center, np.median(mounts[:, :3, 3], axis=0))
    return dict(body_from_tag=mount.tolist(), calibration_frames=ids.tolist())


def summarize(rows):
    valid = [r for r in rows if r["position_mm"] is not None]
    fast = [r for r in valid if r["speed_m_s"] is not None and r["speed_m_s"] > .5]

    def metrics(samples):
        result = dict(count=len(samples))
        for key in ("position_mm", "rotation_deg"):
            values = [r[key] for r in samples]
            if values:
                result[key] = dict(mean=float(np.mean(values)), p95=float(np.percentile(values, 95)))
        return result

    return dict(total=len(rows), lost=sum(r["status"] == "lost" for r in rows),
                invalid_reference=sum(not r["reference_valid"] for r in rows),
                all=metrics(valid), fast=metrics(fast),
                visual=metrics([r for r in valid if r["status"] != "interpolated"]),
                interpolated=metrics([r for r in valid if r["status"] == "interpolated"]))


def score(side, stamps, exposure, status, poses, truth):
    status = np.asarray(status)
    supported = np.isfinite(truth).all(axis=(1, 2))
    valid = supported & (status != "lost")
    position = np.full(len(stamps), np.nan)
    angle = np.full(len(stamps), np.nan)
    if valid.any():
        position[valid] = np.linalg.norm(poses[valid, :3, 3]-truth[valid, :3, 3], axis=1)*1000
        relative = truth[valid, :3, :3].transpose(0, 2, 1) @ poses[valid, :3, :3]
        angle[valid] = np.degrees(Rotation.from_matrix(relative).magnitude())
    velocity = np.gradient(truth[:, :3, 3], (exposure-exposure[0])*1.e-6, axis=0)
    speed = np.linalg.norm(velocity, axis=1)
    speed[~supported] = np.nan
    return [dict(side=side, frame=i, timestamp_us=int(t), exposure_timestamp_us=int(exposure[i]),
                 status=str(status[i]), reference_valid=bool(supported[i]),
                 speed_m_s=float(speed[i]) if np.isfinite(speed[i]) else None,
                 position_mm=float(position[i]) if valid[i] else None,
                 rotation_deg=float(angle[i]) if valid[i] else None)
            for i, t in enumerate(stamps)]


def run(args, *, reference=None, tracks=None, quiet=False):
    fitting = args.calibration is None
    stream = "raw" if fitting else args.stream
    if tracks is None:
        tracks = {s: load_tracking(args.tracking, s, args.exposure_offset_us, stream) for s in HANDS}
    stamps, exposure = tracks["left"][:2]
    if any(not np.array_equal(a, b) for a, b in zip(tracks["left"][:2], tracks["right"][:2])):
        raise ValueError("Both grippers must use the same camera and exposure times")
    if fitting:
        policy = dict(head_reference=args.head_reference or "sdk", vector_clock=args.vector_clock)
    else:
        fixed = json.loads(args.calibration.read_text())
        if fixed["format"] != 1:
            raise ValueError("Unsupported UMI2 calibration")
        if args.head_reference or args.vector_clock:
            raise ValueError("Reference and timing policies are frozen in the calibration")
        policy = fixed.get("policy", dict(head_reference="sdk", vector_clock=False))
    if policy["head_reference"] not in ("sdk", "stable"):
        raise ValueError("Unknown head reference")
    if reference is None:
        imu, head_rows = None, []
        bodies, templates = load_bodies(args.nokov, head_rows=head_rows)
    else:
        raw_bodies, templates, head_rows, imu = reference
        bodies = raw_bodies.copy()
    # Keep the same scalar clock for both methods so marker effects can be isolated.
    clock = sync_info(args, bodies[HEAD], stamps, vector=policy["vector_clock"], imu=imu)
    audit = {}
    if policy["head_reference"] == "stable":
        from umi2_head import stable_head

        template = templates[HEAD] if fitting else fixed["templates_mm"][HEAD]
        bodies[HEAD], audit = stable_head(head_rows, template)
    poses = sample(bodies, exposure, clock)
    metadata = dict(nokov=str(args.nokov.resolve()), tracking=str(args.tracking.resolve()),
                    first_us=int(stamps[0]), last_us=int(stamps[-1]))
    if not fitting and getattr(args, "filtered_csv", None):
        metadata["filtered_csv"] = str(args.filtered_csv.resolve())
    if fitting:
        head_from_world = np.linalg.inv(poses[HEAD])
        ids, chunks = {}, []
        for side, name in HANDS.items():
            relative = head_from_world @ poses[name]
            ids[side] = calibration_ids(args.tracking/side/"global_poses.csv", stamps, tracks[side][2], relative)
            chunks.append((relative[ids[side]], tracks[side][3][ids[side]]))
        if args.fit_mounts:
            head, metadata["jacobian_condition"] = fit_head(chunks)
        else:
            head = rigid(json.loads(args.head_mount.read_text())["head_from_cam"])
            metadata["head_mount"] = str(args.head_mount.resolve())
        result = dict(format=1, training=metadata, head_from_cam=head.tolist(), templates_mm=templates, hands={})
        correction = {name: np.eye(4) for name in bodies}
    else:
        head = rigid(fixed["head_from_cam"])
        registration = {k: marker_registration(fixed["templates_mm"][k], v) for k, v in templates.items()
                        if k != HEAD or policy["head_reference"] == "sdk"}
        if policy["head_reference"] == "stable":
            # The marker fit already maps calibration coordinates directly into the room.
            registration[HEAD] = np.eye(4), dict(source="frozen_marker_template")
        correction = {k: x[0] for k, x in registration.items()}
        prior = fixed["training"]
        overlap = prior["first_us"] <= stamps[-1] and stamps[0] <= prior["last_us"]
        result = dict(source=metadata, calibration=str(args.calibration.resolve()), training=prior,
                      overlaps_training=bool(overlap), stream=stream,
                      marker_registration={k: x[1] for k, x in registration.items()}, sides={})

    result.update(policy=policy, head_fit=audit)
    camera_from_world = np.linalg.inv(poses[HEAD] @ correction[HEAD] @ head)
    rows = []
    for side, name in HANDS.items():
        _, _, status, visual, tag = tracks[side]
        camera_from_body = camera_from_world @ poses[name]
        if fitting:
            mount = fit_hand(ids[side], visual, camera_from_body)
            result["hands"][side] = dict(reference_tag_id=tag, **mount)
        else:
            mount = fixed["hands"][side]
            if tag != mount["reference_tag_id"]:
                raise ValueError(f"Reference tag mismatch for {side}")
            truth = camera_from_body @ correction[name] @ rigid(mount["body_from_tag"])
            samples = score(side, stamps, exposure, status, visual, truth)
            result["sides"][side] = summarize(samples)
            rows.extend(samples)

    args.output.mkdir(parents=True, exist_ok=True)
    if not fitting:
        result["combined"] = summarize(rows)
        with (args.output/"per_pose.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    target = args.output/("calibration.json" if fitting else "summary.json")
    target.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    (args.output/"head_clock.json").write_text(json.dumps(clock, indent=2, allow_nan=False)+"\n")
    if not quiet:
        print(target)
        if not fitting:
            print("Overlaps training:", result["overlaps_training"])
            print(json.dumps(result["combined"], indent=2))
    return result, rows, clock


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tracking", type=Path, required=True, help="UMI2 output containing left/ and right/")
    parser.add_argument("--nokov", type=Path, required=True, help="Directory containing raw Nokov CSV files")
    sync = parser.add_mutually_exclusive_group(required=True)
    sync.add_argument("--clock", type=Path, help="Previously estimated head_clock.json for this session")
    sync.add_argument("--ego", type=Path, help="EGOViewer directory for head-only clock alignment")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--fit-mounts", action="store_true", help="Fit head and hand mounts on calibration data")
    mode.add_argument("--head-mount", type=Path, help="Fit hand mounts using a known head_from_cam JSON")
    mode.add_argument("--calibration", type=Path, help="Evaluate using frozen calibration.json")
    parser.add_argument("--head-reference", choices=["sdk", "stable"],
                        help="Calibration only. Use SDK poses or a continuously visible fixed marker set")
    parser.add_argument("--vector-clock", action="store_true",
                        help="Calibration only. Verify clock shifts against signed gyro increments")
    parser.add_argument("--stream", choices=["raw", "filtered"], default="filtered")
    parser.add_argument("--exposure-offset-us", type=int, help="Exposure minus nominal timestamp in microseconds")
    parser.add_argument("--output", type=Path, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
