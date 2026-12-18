"""Nokov-only head reference and independent IMU clock cross-check for UMI2."""
from collections import Counter

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

from clean_nokov_rigid_body_poses import kabsch


def stable_head(rows, template_mm):
    """Keep one visible marker set throughout a take, in the frozen body frame."""
    if len(rows) < 2:
        raise ValueError("Insufficient head marker samples")
    template = {int(key): np.asarray(x, dtype=float) for key, x in template_mm.items()}
    common = set(template)
    visibility = Counter()
    for row in rows:
        visible = {i for i, _ in row.markers}
        if len(visible) != len(row.markers):
            raise ValueError("Duplicate head marker ID")
        common.intersection_update(visible)
        visibility[len(visible)] += 1
    ids = sorted(common)
    if len(ids) < 3:
        raise ValueError("Fewer than three head markers are continuously visible")
    local = np.array([template[i] for i in ids])
    # A nearly straight marker cluster has an ill-conditioned roll angle.
    singular = np.linalg.svd(local-local.mean(0), compute_uv=False)
    if singular[1] < 5.:
        raise ValueError("Insufficient transverse spread of common head markers")
    samples, residuals = [], []
    for row in rows:
        markers = dict(row.markers)
        measured = np.array([markers[i] for i in ids])
        solution = kabsch(local, measured)
        if solution is None:
            continue
        pose, rms = solution
        if not np.isfinite(rms) or rms > 2.:
            continue
        samples.append((row.timestamp, row.frame_no, pose.position_mm, pose.rotation.as_quat()))
        residuals.append(rms)
    if len(samples) < 2:
        raise ValueError("No reliable head marker fits")
    head = tuple(np.asarray(v) for v in zip(*samples))
    audit = dict(marker_ids=ids, visible_counts=dict(visibility), input_frames=len(rows),
                 accepted=len(samples), transverse_spread_mm=float(singular[1]),
                 marker_rms_p95_mm=float(np.percentile(residuals, 95)))
    return head, audit


def vector_clock(gyro_ns, rates, head, coarse_ms):
    """Check the scalar clock with signed rotations from two disjoint intervals."""
    if (len(gyro_ns) < 2 or np.any(np.diff(gyro_ns) <= 0)
            or not np.isfinite(rates).all()):
        return dict(applied_ms=0., reason="invalid_imu_samples")
    t = (gyro_ns-gyro_ns[0])*1.e-9
    times, frames, _, quats = head
    h = (times*1000000-gyro_ns[0])*1.e-9-coarse_ms*.001
    span = 10
    a, b = h[:-span], h[span:]
    dt = b-a
    valid = ((a > .06) & (b < t[-1]-.06) & (dt > 0) & (dt < .15)
             & (frames[span:]-frames[:-span] == span))
    if valid.sum() < 200 or np.max(np.diff(t)) > .01:
        return dict(applied_ms=0., reason="insufficient_continuous_motion")
    rot = Rotation.from_quat(quats)
    observed = (rot[:-span].inv()*rot[span:]).as_rotvec()/dt[:, None]
    integral = cumulative_trapezoid(rates, t, axis=0, initial=0)

    def fit(mask):
        start, stop = a[mask], b[mask]
        if len(start) < 100:
            return None
        target = observed[mask]-observed[mask].mean(axis=0)
        if np.linalg.svd(target, compute_uv=False)[1]/np.sqrt(len(start)) < .01:
            return None

        def loss(delta_ms):
            shift = .001*delta_ms
            angles = np.column_stack([np.interp(stop-shift, t, x)-np.interp(start-shift, t, x)
                                      for x in integral.T])
            rates_imu = angles/(stop-start)[:, None]
            rates_imu -= rates_imu.mean(axis=0)
            if np.linalg.svd(rates_imu, compute_uv=False)[1]/np.sqrt(len(start)) < .01:
                return np.inf
            weights = np.ones(len(target))
            for _ in range(4):
                basis = Rotation.align_vectors(target, rates_imu, weights=weights)[0]
                err = np.linalg.norm(target-basis.apply(rates_imu), axis=1)
                weights = 1/np.maximum(.025, err)
            return float(np.mean(np.sqrt(err**2+.025**2)))

        initial = loss(0.)
        if not np.isfinite(initial):
            return None
        result = minimize_scalar(loss, bounds=(-40., 40.), method="bounded")
        if not result.success or abs(result.x) > 39.9:
            return None
        return dict(delta_ms=float(result.x), initial_cost=initial, fitted_cost=result.fun,
                    intervals=len(start))

    fits = {key: fit(mask) for key, mask in (("first", valid & (b < t[-1]/2)),
                                             ("second", valid & (a >= t[-1]/2)), ("full", valid))}
    if None in fits.values():
        return dict(applied_ms=0., reason="weak_or_ambiguous_rotation", fits=fits)
    offsets = np.array([r["delta_ms"] for r in fits.values()])
    consistent = (np.ptp(offsets) <= 1. and np.min(np.abs(offsets)) >= 1.
                  and all(r["fitted_cost"] < r["initial_cost"] for r in fits.values()))
    return dict(applied_ms=fits["full"]["delta_ms"] if consistent else 0.,
                reason="consistent" if consistent else "inconsistent_or_small", fits=fits)


def gyro_check(imu, sdk, stable, rows, head_from_cam, correction, offset_ms):
    """Check both references against gyro increments at the same SDK clock offset."""
    ns, rates, cam = imu
    time = (ns-ns[0])*1e-9
    stamps, frames, _, quats = sdk
    ids = np.searchsorted(stamps, stable[0])
    if not np.array_equal(stamps[ids], stable[0]) or not np.array_equal(frames[ids], stable[1]):
        raise ValueError("Unmatched head reference frames")
    t = (stamps[ids]*1000000-ns[0])*1e-9-offset_ms*.001
    inside = (t >= 0) & (t <= time[-1])
    valid = inside[1:] & inside[:-1] & (np.diff(stable[1]) == 1) & (np.diff(stable[0]) <= 18)
    # Do not integrate across missing IMU packets.
    gaps = np.r_[0, np.cumsum(np.diff(time) > .01)]
    left = np.maximum(0, np.searchsorted(time, t[:-1], side="right")-1)
    right = np.minimum(len(time)-1, np.searchsorted(time, t[1:]))
    valid &= gaps[left] == gaps[right]
    counts = np.array([len(rows[i].markers) for i in ids])
    switches = valid & (np.diff(counts) != 0)
    basis = np.asarray(head_from_cam)[:3, :3] @ np.asarray(cam["T_cam_imu"])[:3, :3]
    integral = cumulative_trapezoid(rates @ basis.T, time, axis=0, initial=0)
    angles = np.column_stack([np.interp(t, time, x) for x in integral.T])
    modes = {"sdk": Rotation.from_quat(quats[ids])*Rotation.from_matrix(correction[:3, :3]),
             "stable": Rotation.from_quat(stable[3])}
    result = dict(adjacent=int(valid.sum()), switches=int(switches.sum()))
    for name, rot in modes.items():
        delta = (rot[:-1].inv()*rot[1:]).as_rotvec()-np.diff(angles, axis=0)
        error = np.rad2deg(np.linalg.norm(delta, axis=1))
        result[name] = {}
        for key, mask in (("switch", switches), ("all", valid)):
            result[name][key+"_mean_deg"] = float(error[mask].mean()) if mask.any() else None
            result[name][key+"_p95_deg"] = float(np.percentile(error[mask], 95)) if mask.any() else None
    return result


def fuse_head_rotations(world_from_head, exposure_us, imu, head_from_cam):
    """Offline complementary filter at exposure times, preserving Nokov translations.

    Integrate body-frame gyro samples on SO(3). Smooth the difference between
    optical and integrated attitudes in the world frame, never the motion itself.
    Gaps split the integration. Never invent missing optical poses.
    """
    ns, gyro, calibration = imu
    shift = float(calibration["timeshift_cam_imu"])
    basis = head_from_cam[:3, :3] @ np.asarray(calibration["T_cam_imu"], float)[:3, :3]
    if (basis.shape != (3, 3) or not np.allclose(basis.T @ basis, np.eye(3), atol=1e-5)
            or np.linalg.det(basis) < 0 or not np.isfinite(shift)):
        raise ValueError("Invalid camera to IMU calibration")
    if (len(ns) < 2 or gyro.shape != (len(ns), 3) or not np.isfinite(gyro).all()
            or not np.all(np.diff(ns) > 0) or not np.all(np.diff(exposure_us) > 0)
            or world_from_head.shape != (len(exposure_us), 4, 4)):
        raise ValueError("Invalid IMU or exposure samples")

    target = (exposure_us-exposure_us[0])*1e-6 + shift
    samples = (ns-exposure_us[0]*1000)*1e-9
    # Split at optical dropouts, unusually long frame intervals, and IMU gaps.
    valid = np.isfinite(world_from_head).all(axis=(1, 2))
    inside = valid & (target >= samples[0]) & (target <= samples[-1])
    gaps = np.r_[0, np.cumsum(np.diff(samples) > .010)]
    left = np.clip(np.searchsorted(samples, target[:-1], side="right")-1, 0, len(ns)-1)
    right = np.clip(np.searchsorted(samples, target[1:]), 0, len(ns)-1)
    connected = inside[:-1] & inside[1:] & (gaps[left] == gaps[right]) & (np.diff(target) <= .055)
    out = world_from_head.copy()
    used = np.zeros(len(target), bool)
    sigma = .100
    rates = gyro @ basis.T
    for ids in np.split(np.arange(len(target)), np.flatnonzero(~connected)+1):
        if len(ids) < 3:
            continue
        times = target[ids]
        imu_times = samples[(samples > times[0]) & (samples < times[-1])]
        grid = np.union1d(times, imu_times)
        omega = np.stack([np.interp(grid, samples, axis) for axis in rates.T], axis=1)
        steps = Rotation.from_rotvec(.5*(omega[:-1]+omega[1:])*np.diff(grid)[:, None]).as_matrix()
        path = np.empty((len(grid), 3, 3))
        path[0] = np.eye(3)
        for j, step in enumerate(steps):
            path[j+1] = path[j] @ step
        integrated = Rotation.from_matrix(path[np.searchsorted(grid, times)])
        absolute = Rotation.from_matrix(world_from_head[ids, :3, :3])
        drift = (absolute * integrated.inv()).as_quat()
        # Keep the local quaternion mean on one hemisphere across sign changes.
        drift[1:] *= np.cumprod(np.where((drift[1:]*drift[:-1]).sum(axis=1) < 0, -1, 1))[:, None]
        smoothed = np.empty_like(drift)
        lo = np.searchsorted(times, times-3*sigma)
        hi = np.searchsorted(times, times+3*sigma, side="right")
        for j, (a, b) in enumerate(zip(lo, hi)):
            weights = np.exp(-.5*((times[a:b]-times[j])/sigma)**2)
            smoothed[j] = weights @ drift[a:b]
        out[ids, :3, :3] = (Rotation.from_quat(smoothed)*integrated).as_matrix()
        used[ids] = True
    if not used.any():
        raise ValueError("Insufficient continuous optical and inertial coverage")
    before = Rotation.from_matrix(world_from_head[used, :3, :3])
    after = Rotation.from_matrix(out[used, :3, :3])
    change = np.degrees((before.inv()*after).magnitude())
    return out, dict(sigma_s=sigma, fused=int(used.sum()), optical_fallback=int((valid & ~used).sum()),
                     missing=int((~valid).sum()), change_median_deg=float(np.median(change)),
                     change_p95_deg=float(np.percentile(change, 95)))
