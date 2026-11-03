#!/usr/bin/env python3
"""TCP pivot calibration and explicit composition with a calibrated mount.

T_A_B maps B coordinates into A coordinates. All translations are metres.
Inputs must already be selected for real TCP contact, tracking health and a
stable closed-gripper configuration. Motionlessness does not establish contact.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

from pico_tracker_validation_core import average_transforms, inverse_transform


def poses(value):
    a = np.asarray(value, dtype=float)
    if a.ndim != 3 or a.shape[1:] != (4, 4) or len(a) == 0:
        raise ValueError("expected non-empty (N,4,4) poses")
    if not np.isfinite(a).all():
        raise ValueError("poses contain non-finite values")
    if not np.allclose(a[:, 3, :], [0, 0, 0, 1], atol=1e-8, rtol=0):
        raise ValueError("invalid homogeneous last row")
    r = a[:, :3, :3]
    if not np.allclose(r.transpose(0, 2, 1) @ r, np.eye(3), atol=1e-5, rtol=0):
        raise ValueError("rotation matrices must be orthonormal")
    if not np.allclose(np.linalg.det(r), 1, atol=1e-5, rtol=0):
        raise ValueError("rotation matrices must have determinant +1")
    return a


def matrix(value):
    return poses(np.asarray(value, dtype=float)[None])[0]


def stable_pose(value, max_position_mm=1.0, max_rotation_deg=0.5):
    """Aggregate one already labelled contact interval, not many orientations.

    Thresholds are configurable motion checks, not accuracy acceptance limits.
    Source marker/confidence health has to be checked before calling this.
    """
    a = poses(value)
    p = np.median(a[:, :3, 3], axis=0)
    r = Rotation.from_matrix(a[:, :3, :3]).mean()
    position = np.linalg.norm(a[:, :3, 3] - p, axis=1) * 1000
    angle = np.degrees((r.inv() * Rotation.from_matrix(a[:, :3, :3])).magnitude())
    if position.max() > max_position_mm or angle.max() > max_rotation_deg:
        raise ValueError("contact interval is moving; trim to a stable interval")
    t = np.eye(4)
    t[:3, :3] = r.as_matrix()
    t[:3, 3] = p
    return t


def pivot_calibrate(value, huber_delta_mm=1.0, max_condition=1e4, max_iterations=60):
    """Solve R_i u + t_i = c for local TCP point u and fixed world point c.

    One input pose per contact orientation gives equal weight to orientations.
    Robust fitting uses a Huber weight on each *3D point residual norm*.
    All input residuals and weights remain in the result; no rows disappear.
    """
    a = poses(value)
    if len(a) < 3:
        raise ValueError("need at least 3 sufficiently different orientations; use 20-30")
    if not np.isfinite(huber_delta_mm) or huber_delta_mm <= 0:
        raise ValueError("huber_delta_mm must be positive")
    design = np.concatenate(
        [a[:, :3, :3], -np.broadcast_to(np.eye(3), (len(a), 3, 3))], axis=2
    ).reshape(-1, 6)
    rhs = -a[:, :3, 3].reshape(-1)
    s = np.linalg.svd(design, compute_uv=False)
    rank = np.linalg.matrix_rank(design)
    condition = float(s[0] / s[-1]) if s[-1] > 0 else float("inf")
    if rank < 6 or condition > max_condition:
        raise ValueError(
            f"degenerate/ill-conditioned orientations: rank={rank}, condition={condition:.3g}; "
            "collect rotations about multiple non-parallel axes"
        )
    delta = huber_delta_mm / 1000
    weights = np.ones(len(a))
    theta = np.linalg.lstsq(design, rhs, rcond=None)[0]
    for _ in range(max_iterations):
        norms = np.linalg.norm((design @ theta - rhs).reshape(-1, 3), axis=1)
        weights = np.minimum(1.0, delta / np.maximum(norms, 1e-15))
        root_w = np.repeat(np.sqrt(weights), 3)
        new, _, weighted_rank, _ = np.linalg.lstsq(
            design * root_w[:, None], rhs * root_w, rcond=None
        )
        if weighted_rank < 6:
            raise ValueError("weighted fit lost rank")
        change = np.linalg.norm(new - theta)
        theta = new
        if change < 1e-11:
            break
    residuals = np.linalg.norm((design @ theta - rhs).reshape(-1, 3), axis=1)
    weights = np.minimum(1.0, delta / np.maximum(residuals, 1e-15))
    return {
        "point_local_m": theta[:3].tolist(),
        "fixed_point_world_m": theta[3:].tolist(),
        "pose_count": len(a),
        "rank": int(rank),
        "condition": condition,
        "singular_values": s.tolist(),
        "huber_delta_mm": float(huber_delta_mm),
        "residuals_3d_mm": (residuals * 1000).tolist(),
        "weights": weights.tolist(),
        "rmse_3d_all_mm": float(np.sqrt(np.mean(residuals ** 2)) * 1000),
        "p95_3d_all_mm": float(np.percentile(residuals, 95) * 1000),
        "max_3d_all_mm": float(residuals.max() * 1000),
        "weighted_rmse_3d_mm": float(np.sqrt(np.average(residuals ** 2, weights=weights)) * 1000),
    }


def translation_axis_in_body(value, max_rotation_deg=0.5,
                             min_span_m=0.05, max_lateral_mm=1.0):
    """Fit one guided +TCP-axis translation with constant gripper orientation.

    The fixture must establish that motion really follows the intended positive
    TCP axis. Data alone cannot verify that physical correspondence.
    Different guided runs may use different constant gripper orientations.
    """
    a = poses(value)
    if len(a) < 3:
        raise ValueError("need at least 3 poses in each guided translation")
    r = Rotation.from_matrix(a[:, :3, :3]).mean()
    angle = np.degrees((r.inv() * Rotation.from_matrix(a[:, :3, :3])).magnitude())
    if angle.max() > max_rotation_deg:
        raise ValueError("guided translation contains excessive gripper rotation")
    p = a[:, :3, 3]
    center = p.mean(axis=0)
    _, _, vh = np.linalg.svd(p - center, full_matrices=False)
    axis_world = vh[0]
    forward = p[-1] - p[0]
    if np.linalg.norm(forward) < min_span_m:
        raise ValueError("guided run must move far enough in the labelled positive direction")
    if np.dot(axis_world, forward) < 0:
        axis_world = -axis_world
    along = (p - center) @ axis_world
    lateral = np.linalg.norm((p - center) - along[:, None] * axis_world, axis=1)
    if lateral.max() * 1000 > max_lateral_mm:
        raise ValueError("guided motion is insufficiently straight")
    return r.inv().apply(axis_world), {
        "span_m": float(np.ptp(along)),
        "max_lateral_mm": float(lateral.max() * 1000),
        "max_rotation_deg": float(angle.max()),
    }


def rotation_from_xy(x_in_body, y_in_body, orthogonality_tolerance_deg=5.0):
    """Columns are +TCP X/Y/Z axes expressed in body B.

    X is the primary datum; Y is orthogonalized against it, Z = X cross Y.
    Reject strongly inconsistent measured directions instead of hiding them.
    """
    x, y = np.asarray(x_in_body, float), np.asarray(y_in_body, float)
    if x.shape != (3,) or y.shape != (3,) or not np.isfinite([x, y]).all():
        raise ValueError("axes must be finite three-vectors")
    if min(np.linalg.norm(x), np.linalg.norm(y)) < 1e-10:
        raise ValueError("axis has zero length")
    x = x / np.linalg.norm(x)
    y = y / np.linalg.norm(y)
    angle = float(np.degrees(np.arccos(np.clip(x @ y, -1, 1))))
    if abs(angle - 90) > orthogonality_tolerance_deg:
        raise ValueError(f"direction datums inconsistent: angle={angle:.3f} deg")
    y = y - x * (x @ y)
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)]), angle


def rotation_from_named_axes(directions, tolerance_deg=5.0):
    """Build a right-handed TCP frame from two positive, named axis datums."""
    names = [name for name in "xyz" if name in directions]
    if len(names) != 2 or set(directions) != set(names):
        raise ValueError("provide exactly two of the named positive axes x/y/z")
    a, b = (np.asarray(directions[k], dtype=float) for k in names)
    primary, measured = rotation_from_xy(a, b, tolerance_deg)
    result = np.zeros((3, 3))
    i, j = ("xyz".index(k) for k in names)
    result[:, i], result[:, j] = primary[:, 0], primary[:, 1]
    missing = ({0, 1, 2} - {i, j}).pop()
    result[:, missing] = np.cross(result[:, i], result[:, j]) * (1 if (i, j) in ((0, 1), (1, 2), (2, 0)) else -1)
    matrix(np.block([[result, np.zeros((3, 1))], [np.zeros((1, 3)), np.ones((1, 1))]]))
    return result, measured


def fit_mounts(training, max_condition=1e4):
    """Fit N_i X_side = Y P_i from separately averaged static plateaus.

    Only supplied training plateaus participate. All sides share one Y. Each
    orientation has equal weight; sides have equal total weight.
    """
    from calibrate_ego_vio_nokov import solve_x

    def pack(t):
        return np.r_[Rotation.from_matrix(t[:3, :3]).as_rotvec(), t[:3, 3]]

    def unpack(v):
        t = np.eye(4)
        t[:3, :3] = Rotation.from_rotvec(v[:3]).as_matrix()
        t[:3, 3] = v[3:]
        return t

    initial, worlds, diagnostics = {}, [], {}
    for side, (n, p) in training.items():
        n, p = poses(n), poses(p)
        if len(n) != len(p) or len(n) < 6:
            raise ValueError(f"{side}: need at least 6 paired mount pose plateaus")
        am, bm = [], []
        for i in range(len(n)):
            for j in range(i + 1, len(n)):
                a, b = inverse_transform(n[i]) @ n[j], inverse_transform(p[i]) @ p[j]
                if min(Rotation.from_matrix(a[:3, :3]).magnitude(),
                       Rotation.from_matrix(b[:3, :3]).magnitude()) >= np.deg2rad(3):
                    am.append(a)
                    bm.append(b)
        if len(am) < 6:
            raise ValueError(f"{side}: insufficient mount rotations")
        design = np.vstack([a[:3, :3] - np.eye(3) for a in am])
        singular = np.linalg.svd(design, compute_uv=False)
        if np.linalg.matrix_rank(design) < 3 or singular[0] / singular[-1] > max_condition:
            raise ValueError(f"{side}: degenerate mount rotations; use non-parallel rotation axes")
        initial[side], diagnostics[side] = solve_x(am, bm)
        worlds.append(average_transforms(n @ initial[side][None] @ inverse_transform(p)))
    if not initial:
        raise ValueError("no mount training data")
    sides = list(initial)
    start = np.r_[pack(average_transforms(np.asarray(worlds))),
                  np.concatenate([pack(initial[s]) for s in sides])]

    def residual(v):
        y = unpack(v[:6])
        blocks = []
        for k, side in enumerate(sides):
            n, p = (np.asarray(a) for a in training[side])
            x = unpack(v[6 * (k + 1):6 * (k + 2)])
            delta = inverse_transform(n @ x[None]) @ (y[None] @ p)
            weight = np.sqrt(len(n))
            blocks.extend([delta[:, :3, 3].reshape(-1) / (.01 * weight),
                           Rotation.from_matrix(delta[:, :3, :3]).as_rotvec().reshape(-1)
                           / (np.deg2rad(1) * weight)])
        return np.concatenate(blocks)

    fit = least_squares(residual, start, loss="soft_l1", max_nfev=1000)
    singular = np.linalg.svd(fit.jac, compute_uv=False)
    condition = float(singular[0] / singular[-1]) if singular[-1] > 0 else float("inf")
    if not fit.success or np.linalg.matrix_rank(fit.jac) < len(start) or condition > max_condition:
        raise ValueError(f"mount fit failed/degenerate: {fit.message}, condition={condition:.3g}")
    return (unpack(fit.x[:6]),
            {side: unpack(fit.x[6 * (k + 1):6 * (k + 2)]) for k, side in enumerate(sides)},
            {"condition": condition, "nfev": int(fit.nfev), "initialization": diagnostics})


def tcp_from_body(T_body_tracker, point_body, R_body_tcp=None):
    """Convert the measured point/frame into the exact Tracker body convention.

    R_body_tcp=None returns a point only. Never invent an identity or CAD
    rotation and present it as an independently calibrated TCP frame.
    """
    x = matrix(T_body_tracker)
    u = np.asarray(point_body, dtype=float)
    if u.shape != (3,) or not np.isfinite(u).all():
        raise ValueError("point_body must be a finite three-vector")
    point_tracker = x[:3, :3].T @ (u - x[:3, 3])
    if R_body_tcp is None:
        return point_tracker, None
    z = np.eye(4)
    z[:3, :3] = R_body_tcp
    z[:3, 3] = u
    matrix(z)
    result = np.linalg.inv(x) @ z
    return point_tracker, matrix(result)


def pose_record(value):
    t = matrix(value)
    q = Rotation.from_matrix(t[:3, :3]).as_quat()
    return {"matrix": t.tolist(), "translation_m": t[:3, 3].tolist(),
            "quaternion_wxyz": q[[3, 0, 1, 2]].tolist()}


def compare_with_cad(point_tracker, full_matrix, cad):
    cad = matrix(cad)
    d = (np.asarray(point_tracker) - cad[:3, 3]) * 1000
    result = {"translation_delta_tracker_xyz_mm": d.tolist(),
              "translation_distance_mm": float(np.linalg.norm(d))}
    if full_matrix is not None:
        relative_r = cad[:3, :3].T @ full_matrix[:3, :3]
        result["rotation_difference_deg"] = float(np.degrees(Rotation.from_matrix(relative_r).magnitude()))
    return result


def calibrate(data, base_dir=Path(".")):
    if not str(data.get("tcp_definition", "")).strip():
        raise ValueError("record tcp_definition, including closed-tip reference and axis convention")
    pivot = pivot_calibrate(data["nokov_contact_poses_m"], data.get("huber_delta_mm", 1.0))
    x = data.get("T_body_tracker")
    if x is None:
        mount = json.loads((base_dir / data["mount_json"]).read_text())
        x = mount["pairs"][data["side"]]["T_Bs_Ts"]["matrix"]
    rotation = None
    diagnostics = None
    if "positive_axis_runs" in data:
        runs = data["positive_axis_runs"]
        ax, dx = translation_axis_in_body(runs["+x"])
        ay, dy = translation_axis_in_body(runs["+y"])
        rotation, angle = rotation_from_xy(ax, ay)
        diagnostics = {"+x": dx, "+y": dy, "measured_xy_angle_deg": angle}
    point, full = tcp_from_body(x, pivot["point_local_m"], rotation)
    result = {
        "status": "full_pose" if full is not None else "position_only",
        "synthetic_only": bool(data.get("synthetic_only", False)),
        "tcp_definition": data["tcp_definition"],
        "method": "Nokov pivot in B; independently calibrated T_B_Tracker; optional guided TCP axes",
        "translation_m": point.tolist(),
        "pivot_diagnostics": pivot,
        "rotation_provenance": "two mechanically established positive TCP-axis runs" if full is not None else "not measured",
    }
    if full is not None:
        result["T_tracker_tcp"] = pose_record(full)
        result["direction_diagnostics"] = diagnostics
    if "cad_T_tracker_tcp" in data:
        result["cad_comparison"] = compare_with_cad(point, full, data["cad_T_tracker_tcp"])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("output already exists; choose a new output filename")
    data = json.loads(args.input.read_text(encoding="utf-8"))
    result = calibrate(data, args.input.resolve().parent)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"status": result["status"], "translation_m": result["translation_m"],
                      "synthetic_only": result["synthetic_only"], "output": str(args.output)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
