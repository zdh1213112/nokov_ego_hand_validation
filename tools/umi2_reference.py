"""Build an exposure-time Nokov reference without reading UMI2 pose estimates."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

from clean_nokov_rigid_body_poses import build_template, kabsch, load_frames, pose_marker_rms
from synchronize_ego_imu_nokov import interpolate_rigid_poses, read_ego_gyro

HEAD = "orbbec_ego4"
HANDS = {"left": "left_umi2_tag", "right": "right_umi2_tag"}


def matrix(rotation, position):
    result = np.eye(4)
    result[:3, :3] = rotation.as_matrix()
    result[:3, 3] = position
    return result


def rigid(value):
    m = np.asarray(value, dtype=float)
    if (m.shape != (4, 4) or not np.isfinite(m).all()
            or not np.allclose(m[3], [0, 0, 0, 1])
            or not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-6)
            or np.linalg.det(m[:3, :3]) < 0):
        raise ValueError("Expected a proper rigid transform")
    return m


def marker_registration(reference, current):
    """Convert SDK body coordinates using physical markers only, never the test trajectory."""
    ids = sorted(reference.keys() & current.keys())
    if len(ids) < 4:
        raise ValueError("Need four common markers to verify the body definition")
    a, b = (np.array([template[i] for i in ids]) for template in (reference, current))
    fit = kabsch(a, b)
    if fit is None or not np.isfinite(fit[1]) or fit[1] > 1.:
        raise ValueError("Marker geometry changed or marker correspondence is ambiguous")
    pose, rms = fit
    changed = np.mean(np.sum((a-b)**2, axis=1)) > 2.**2
    correction = matrix(pose.rotation, pose.position_mm*.001) if changed else np.eye(4)
    return correction, dict(marker_ids=ids, rms_mm=rms, current_from_calibration=correction.tolist())


def load_bodies(path, *, head_rows=None):
    names = {HEAD, *HANDS.values()}
    _, groups = load_frames(path/"nokov_rigid_bodies.csv", path/"nokov_rigid_body_markers.csv", names)
    bodies, templates = {}, {}
    for name in sorted(names):
        rows = groups.get(name, [])
        template = build_template(rows, 3)
        # Use the same sampling as the original cross-session marker audit.
        templates[name] = {str(i): x.tolist() for i, x in build_template(rows[::8], 3).items()}
        good = [r for r in rows if r.raw_pose is not None
                and len({i for i, _ in r.markers if i in template}) >= 3
                and pose_marker_rms(r.raw_pose, r.markers, template) <= 2.]
        if name == HEAD and head_rows is not None:
            head_rows.extend(good)
        times = np.array([r.timestamp for r in good], dtype=np.int64)
        if len(times) < 2 or np.any(np.diff(times) <= 0):
            raise ValueError(f"Insufficient or nonmonotonic Nokov data for {name}")
        bodies[name] = (times, np.array([r.frame_no for r in good]),
                        np.array([r.raw_pose.position_mm for r in good]),
                        np.array([r.raw_pose.rotation.as_quat() for r in good]))
    return bodies, templates


def head_clock(gyro_ns, gyro, head):
    """Align angular speeds without using gripper motion or tuning against pose error."""
    epoch = gyro_ns[0]
    tg = (gyro_ns-epoch)*1e-9
    tn = (head[0]*1000000-epoch)*1e-9
    dt = np.diff(tn)
    rotation = Rotation.from_quat(head[3])
    regular = (dt > 0) & (dt < .022)
    mid = (tn[1:]+tn[:-1])*.5
    rate = (rotation[:-1].inv()*rotation[1:]).as_rotvec()[regular]/dt[regular, None]

    def speeds(t, v):
        grid = np.arange(t[0], t[-1], .01)
        axes = [gaussian_filter1d(np.interp(grid, t, col), 4) for col in v.T]
        return grid, np.linalg.norm(axes, axis=0)

    eg, es = speeds(tg, gyro)
    ng, ns = speeds(mid[regular], rate)
    good = np.ones(len(ng), bool)
    for i in np.flatnonzero(~regular):
        good &= (ng < tn[i]-.16) | (ng > tn[i+1]+.16)

    def estimate(window):
        def score(offset):
            q = eg + offset
            selected = (window & (q > ng[0]+.16) & (q < ng[-1]-.16)
                        & (np.interp(q, ng, good.astype(float)) > .999))
            if selected.sum() < 100:
                return -1.
            a, b = es[selected], np.interp(q[selected], ng, ns)
            return np.corrcoef(a, b)[0, 1] if min(a.std(), b.std()) > .002 else -1.

        offsets = np.arange(-6., 6.001, .02)
        scores = np.array([score(s) for s in offsets])
        coarse = offsets[scores.argmax()]
        fit = minimize_scalar(lambda x: -score(x), bounds=(coarse-.022, coarse+.022), method="bounded")
        if not fit.success or -fit.fun <= 0 or abs(fit.x) >= 6:
            raise ValueError("Insufficient head motion or clock offset outside search range")
        return dict(offset_ms=1000*fit.x, correlation=-fit.fun,
                    alternative_peak_250ms_away=float(scores[np.abs(offsets-fit.x) > .25].max()))

    window = (eg > .16) & (eg < eg[-1]-.16)
    return dict(full=estimate(window), halves=[estimate(window & m) for m in (eg < eg[-1]/2, eg >= eg[-1]/2)])


def load_imu(ego, stamps):
    import yaml

    files = sorted(ego.glob("part*/*.mcap")) or sorted(ego.glob("*.mcap"))
    if not files:
        raise ValueError("No EGO MCAP recording")
    gyro = [read_ego_gyro(path, "/imu") for path in files]
    ns, rates = (np.concatenate(blocks) for blocks in zip(*gyro))
    ns, idx = np.unique(ns, return_index=True)
    if stamps[0]*1000 < ns[0]-100000000 or stamps[-1]*1000 > ns[-1]+100000000:
        raise ValueError("Tracking timestamps outside EGO recording")
    imu, = ego.glob("*calibration_imu.yaml")
    cal = yaml.safe_load(imu.read_text().replace("%YAML:1.0", ""))
    return ns, rates[idx], cal["cam0"]


def sync_info(args, head, stamps, *, vector=False, imu=None):
    if args.clock:
        info = json.loads(args.clock.read_text())
        if 'nokov' in info and Path(info['nokov']).parent.name != args.nokov.resolve().parent.name:
            raise ValueError("Clock file and Nokov session do not match")
        if vector != ("vector_check" in info):
            raise ValueError("Clock file differs from the calibration clock policy")
        return info
    ns, rates, cam = imu if imu is not None else load_imu(args.ego, stamps)
    clock = head_clock(ns, rates, head)
    info = dict(nokov=str(args.nokov.resolve()), take=args.ego.name, head_clock=clock,
                cam_to_imu_ms=float(cam["timeshift_cam_imu"])*1000)
    if vector:
        from umi2_head import vector_clock

        info["vector_check"] = vector_clock(ns, rates, head, clock["full"]["offset_ms"])
    return info


def sample(bodies, exposure_us, clock):
    epoch = exposure_us[0]
    shift = clock["cam_to_imu_ms"] + clock["head_clock"]["full"]["offset_ms"]
    shift += clock.get("vector_check", {}).get("applied_ms", 0.)
    target = (exposure_us-epoch)*1.e-6 + shift*.001
    poses = {}
    for name, (times, frames, positions, quats) in bodies.items():
        data = interpolate_rigid_poses((times*1000-epoch)*1.e-6, frames, positions, quats, target, .018)
        ok = data["valid"] & (data["right_frame"]-data["left_frame"] == 1)
        if not ok.any():
            raise ValueError(f"No synchronized reference for {name}")
        result = np.full((len(target), 4, 4), np.nan)
        result[ok] = np.eye(4)
        result[ok, :3, :3] = Rotation.from_quat(data["quaternion_xyzw"][ok]).as_matrix()
        result[ok, :3, 3] = data["position_mm"][ok]*.001
        poses[name] = result
    return poses
