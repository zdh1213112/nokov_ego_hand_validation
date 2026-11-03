"""Raw capture and labelled-interval handling for TCP calibration.

All selection is based on each stream's own state, timing and marker geometry.
No inter-system fit error is used to select samples. Raw rows are never filled
or replaced. Events and plateaus use one shared host perf_counter clock.
"""
from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass
import ast
import csv
from pathlib import Path
import re

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import PICO_RAW_TO_FLU
from tcp_pivot_core import matrix, stable_pose


DEFAULT_QUALITY = {
    "trim_s": 0.25, "min_interval_s": 0.5, "min_samples": 20,
    "max_native_gap_s": 0.05, "state_guard_s": 1.0, "bad_guard_s": 0.1,
    "max_step_mm": 100.0, "max_step_deg": 30.0,
    "max_nokov_static_mm": 1.0, "max_pico_static_mm": 2.0,
    "max_static_deg": 0.5, "marker_count": 5,
    "marker_rms_mm": 0.75, "marker_pair_rms_mm": 0.75,
    "marker_origin_mm": 0.25, "marker_rotation_deg": 1.0,
    "min_pivot_poses": 6, "min_check_poses": 3, "max_condition": 1e4,
    "huber_delta_mm": 1.0, "axis_min_span_m": 0.05,
    "axis_max_lateral_mm": 1.0, "axis_max_rotation_deg": 0.5,
    "axes_orthogonality_deg": 5.0,
}


def quality_options(overrides):
    unknown = set(overrides) - set(DEFAULT_QUALITY)
    if unknown:
        raise ValueError(f"unknown quality options: {sorted(unknown)}")
    result = {**DEFAULT_QUALITY, **overrides}
    for k, v in result.items():
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v) or v < 0:
            raise ValueError(f"invalid quality option {k}")
        if k not in ("trim_s", "state_guard_s", "bad_guard_s") and v <= 0:
            raise ValueError(f"{k} must be positive")
    for k in ("min_samples", "marker_count", "min_pivot_poses", "min_check_poses"):
        if int(result[k]) != result[k]:
            raise ValueError(f"{k} must be an integer")
    if result["marker_count"] < 3 or result["min_pivot_poses"] < 3 or result["min_samples"] < 3:
        raise ValueError("need at least 3 markers and 3 pivot orientations")
    return result


def read_csv(path, required=()):
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        missing = set(required) - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path}: missing fields {sorted(missing)}")
        return list(reader)


@dataclass(frozen=True)
class Interval:
    side: str
    kind: str
    role: str
    axis: str | None
    label: str
    start_ns: int
    end_ns: int


EVENT_PATTERN = re.compile(
    r"^(left|right)_(?:(mount|pivot)_(pose|check)(\d+)|axis_([xyz])_(run|check)(\d+))_(start|end)$"
)


def parse_intervals(path):
    opened, seen, result = {}, set(), []
    last_time = 0
    for row in read_csv(path, ("event", "perf_ns", "note")):
        note = row["note"].strip()
        match = EVENT_PATTERN.fullmatch(note)
        if not match:
            if re.match(r"^(left|right)_(mount|pivot|axis)_", note):
                raise ValueError(f"unrecognized TCP event label: {note}")
            continue
        side, kind, role, _, axis, axis_role, _, edge = match.groups()
        t = int(row["perf_ns"])
        if t <= 0 or t < last_time:
            raise ValueError("TCP event host times are invalid or go backwards")
        last_time = t
        base = note.rsplit("_", 1)[0]
        if edge == "start":
            if side in opened or base in seen:
                raise ValueError(f"overlapping or repeated TCP interval: {note}")
            opened[side] = (base, t, kind or "axis", "fit" if (role or axis_role) in ("pose", "run") else "check", axis)
            seen.add(base)
        else:
            if side not in opened or opened[side][0] != base:
                raise ValueError(f"unmatched TCP end event: {note}")
            _, start, kind, role, axis = opened.pop(side)
            if t <= start:
                raise ValueError(f"non-positive TCP interval: {base}")
            result.append(Interval(side, kind, role, axis, base, start, t))
    if opened:
        raise ValueError(f"unclosed TCP start events: {[v[0] for v in opened.values()]}")
    if not result:
        raise ValueError("no TCP event intervals; record mount/pivot/axis start/end labels first")
    return result


def grow_bad(times_ns, bad, guard_s):
    ids = np.flatnonzero(bad)
    if not len(ids):
        return bad.copy()
    delta = int(round(guard_s * 1e9))
    bt = times_ns[ids]
    left = np.searchsorted(bt, times_ns - delta, side="left")
    right = np.searchsorted(bt, times_ns + delta, side="right")
    return right > left


@dataclass
class RawStream:
    rows: list
    host_ns: np.ndarray
    device_ns: np.ndarray
    matrices: np.ndarray
    reasons: list
    diagnostics: list

    @property
    def good(self):
        return np.array([not r for r in self.reasons])


def pose_stream(rows, pico, quality):
    if not rows:
        raise ValueError("selected raw pose stream is empty; check serial/body name")
    host_key = "host_receive_perf_ns" if pico else "receive_perf_ns"
    stamp_key = "motion_timestamp_ns" if pico else "device_timestamp_raw"
    host = np.array([int(r[host_key]) for r in rows], dtype=np.int64)
    # Nokov's recorded device timestamps are integer milliseconds.
    device = np.array([int(r[stamp_key]) * (1 if pico else 1_000_000) for r in rows], dtype=np.int64)
    if np.any(host <= 0) or np.any(np.diff(host) < 0) or np.any(np.diff(device) < 0):
        raise ValueError("raw clock went backwards/invalid; use a new session after a device restart")
    mats = np.repeat(np.eye(4)[None], len(rows), axis=0)
    reasons = [set() for _ in rows]
    g = np.eye(4)
    g[:3, :3] = PICO_RAW_TO_FLU
    for i, row in enumerate(rows):
        if row.get("valid_numeric") != "1" or device[i] <= 0:
            reasons[i].add("invalid_numeric_or_timestamp")
        try:
            unit, keys = (1, ("x_m", "y_m", "z_m")) if pico else (.001, ("x_mm", "y_mm", "z_mm"))
            p = np.array([float(row[k]) for k in keys]) * unit
            q = np.array([float(row[k]) for k in ("qx", "qy", "qz", "qw")])
            if not np.isfinite(np.r_[p, q]).all() or not .5 < np.linalg.norm(q) < 1.5 or np.max(np.abs(p)) >= 1e4:
                raise ValueError("invalid pose")
            mats[i, :3, :3] = Rotation.from_quat(q).as_matrix()
            mats[i, :3, 3] = p
            if pico:
                mats[i] = g @ mats[i] @ g.T
        except (KeyError, ValueError, TypeError):
            reasons[i].add("invalid_pose")
        if pico and (row["duplicate"] == "1" or row["stale"] != "0"):
            reasons[i].add("duplicate_or_stale")
        if i and (device[i] == device[i - 1] or (not pico and row["frame_no"] == rows[i - 1]["frame_no"])):
            reasons[i].add("duplicate_device_frame")
    jumps = np.zeros(len(rows), dtype=bool)
    for i in range(1, len(rows)):
        if reasons[i] or reasons[i - 1]:
            continue
        dp = np.linalg.norm(mats[i, :3, 3] - mats[i - 1, :3, 3]) * 1000
        dr = np.degrees(Rotation.from_matrix(mats[i - 1, :3, :3].T @ mats[i, :3, :3]).magnitude())
        jumps[i] = dp > quality["max_step_mm"] or dr > quality["max_step_deg"]
    for i in np.flatnonzero(grow_bad(host, jumps, quality["bad_guard_s"])):
        reasons[i].add("jump_guard")
    return RawStream(rows, host, device, mats, reasons, [{} for _ in rows])


def load_pico(path, serial, quality, side):
    required = ("tracker_serial", "motion_timestamp_ns", "host_receive_perf_ns", "valid_numeric",
                "tracker_confidence", "tracker_confidence_known", "duplicate", "stale")
    rows = [r for r in read_csv(path, required) if r["tracker_serial"] == serial]
    if any(r.get("tracker_side", side) != side for r in rows):
        raise ValueError(f"serial {serial} has a conflicting physical-side label")
    stream = pose_stream(rows, True, quality)
    bad = np.array([r["tracker_confidence_known"] != "1" or r["tracker_confidence"] != "1" for r in rows])
    for i in np.flatnonzero(grow_bad(stream.host_ns, bad, quality["state_guard_s"])):
        stream.reasons[i].add("confidence_guard")
    return stream


def marker_clouds(path, body):
    clouds = defaultdict(list)
    for r in read_csv(path, ("frame_no", "rigid_body_name", "marker_id", "valid", "x_mm", "y_mm", "z_mm")):
        if r["rigid_body_name"] != body:
            continue
        try:
            p = np.array([float(r[k]) for k in ("x_mm", "y_mm", "z_mm")])
            if r["valid"] == "1" and np.isfinite(p).all() and np.max(np.abs(p)) < 1e7:
                clouds[int(r["frame_no"])].append((int(r["marker_id"]), p))
        except (ValueError, TypeError):
            continue
    return clouds


def load_nokov(pose_path, marker_path, body, intervals, side, quality, template=None):
    rows = [r for r in read_csv(pose_path, ("frame_no", "device_timestamp_raw", "receive_perf_ns", "rigid_body_name", "valid_numeric"))
            if r["rigid_body_name"] == body]
    stream = pose_stream(rows, False, quality)
    clouds = marker_clouds(marker_path, body)
    training = np.zeros(len(rows), dtype=bool)
    trim = int(quality["trim_s"] * 1e9)
    for interval in intervals:
        if interval.side == side and interval.role == "fit" and interval.kind in ("mount", "pivot"):
            training |= (stream.host_ns >= interval.start_ns + trim) & (stream.host_ns <= interval.end_ns - trim)
    if template is None:
        candidates, sets = [], Counter()
        for i in np.flatnonzero(training & stream.good):
            cloud = clouds.get(int(rows[i]["frame_no"]), [])
            ids = tuple(sorted(k for k, _ in cloud))
            if len(ids) == quality["marker_count"] and len(set(ids)) == len(ids):
                candidates.append((i, dict(cloud)))
                sets[ids] += 1
        if not sets:
            raise ValueError(f"{side}: no complete marker cloud in labelled training plateaus")
        ids = sets.most_common(1)[0][0]
        local = []
        for i, cloud in candidates:
            if set(cloud) == set(ids):
                world = np.array([cloud[k] for k in ids])
                local.append((world - stream.matrices[i, :3, 3] * 1000) @ stream.matrices[i, :3, :3])
        a = np.median(np.asarray(local), axis=0)
        template = {str(k): v.tolist() for k, v in zip(ids, a)}
        provenance = "median SDK-inverted markers from labelled training mount/pivot plateaus only"
    else:
        template = {str(int(k)): v for k, v in template.items()}
        provenance = "explicit frozen body-frame marker template in configuration"
    ids = sorted(int(k) for k in template)
    a = np.asarray([template[str(k)] for k in ids], dtype=float)
    if len(ids) != quality["marker_count"] or a.shape != (len(ids), 3) or not np.isfinite(a).all():
        raise ValueError(f"{side}: invalid marker template/count")
    centered = a - a.mean(axis=0)
    if np.linalg.svd(centered, compute_uv=False)[1] < .1:
        raise ValueError(f"{side}: collinear/near-collinear marker geometry")
    tri = np.triu_indices(len(ids), 1)
    distances = np.linalg.norm(a[:, None] - a[None, :], axis=2)[tri]
    for i, row in enumerate(rows):
        cloud = clouds.get(int(row["frame_no"]), [])
        if len(cloud) != len(ids) or {k for k, _ in cloud} != set(ids):
            stream.reasons[i].add("missing_or_duplicate_markers")
            continue
        b = np.array([dict(cloud)[k] for k in ids])
        u, _, vt = np.linalg.svd(centered.T @ (b - b.mean(axis=0)))
        rr = vt.T @ u.T
        if np.linalg.det(rr) < 0:
            vt[-1] *= -1
            rr = vt.T @ u.T
        tr = b.mean(axis=0) - rr @ a.mean(axis=0)
        sdk = stream.matrices[i]
        rms = lambda d: float(np.sqrt(np.mean(np.sum(d * d, axis=1))))
        diag = {
            "sdk_marker_rms_mm": rms(a @ sdk[:3, :3].T + sdk[:3, 3] * 1000 - b),
            "shape_fit_rms_mm": rms(a @ rr.T + tr - b),
            "pair_rms_mm": float(np.sqrt(np.mean((distances - np.linalg.norm(b[:, None] - b[None, :], axis=2)[tri]) ** 2))),
            "sdk_marker_origin_mm": float(np.linalg.norm(tr - sdk[:3, 3] * 1000)),
            "sdk_marker_rotation_deg": float(np.degrees(Rotation.from_matrix(rr.T @ sdk[:3, :3]).magnitude())),
        }
        stream.diagnostics[i] = diag
        if (max(diag["sdk_marker_rms_mm"], diag["shape_fit_rms_mm"]) > quality["marker_rms_mm"]
                or diag["pair_rms_mm"] > quality["marker_pair_rms_mm"]
                or diag["sdk_marker_origin_mm"] > quality["marker_origin_mm"]
                or diag["sdk_marker_rotation_deg"] > quality["marker_rotation_deg"]):
            stream.reasons[i].add("marker_geometry")
    bad = ~stream.good
    for i in np.flatnonzero(grow_bad(stream.host_ns, bad, quality["bad_guard_s"])):
        stream.reasons[i].add("nokov_bad_guard")
    return stream, {"body_positions_mm": template, "source": provenance,
                    "limitation": "internal point-cloud/SDK consistency; not physical visibility or absolute accuracy"}


def extract_interval(stream, interval, quality, stable=False, pico=False):
    trim = int(quality["trim_s"] * 1e9)
    start, end = interval.start_ns + trim, interval.end_ns - trim
    ids = np.flatnonzero((stream.host_ns >= start) & (stream.host_ns <= end))
    if len(ids) < quality["min_samples"]:
        raise ValueError(f"too few samples after trimming ({len(ids)})")
    # Require capture coverage through both ends, not just a small surviving island.
    gap_ns = quality["max_native_gap_s"] * 1e9
    if stream.host_ns[ids[0]] - start > gap_ns or end - stream.host_ns[ids[-1]] > gap_ns:
        raise ValueError("capture does not cover both interval boundaries")
    if (stream.host_ns[ids[-1]] - stream.host_ns[ids[0]]) / 1e9 < quality["min_interval_s"]:
        raise ValueError("interval too short after trimming")
    if not stream.good[ids].all():
        reasons = Counter(k for i in ids for k in stream.reasons[i])
        raise ValueError(f"unhealthy native frames: {dict(reasons)}")
    if max(np.diff(stream.host_ns[ids]).max(), np.diff(stream.device_ns[ids]).max()) > gap_ns:
        raise ValueError("native frame gap exceeds quality limit")
    mats = stream.matrices[ids]
    if stable:
        return stable_pose(mats, quality["max_pico_static_mm"] if pico else quality["max_nokov_static_mm"], quality["max_static_deg"])
    return mats


def read_cad_python(path, side):
    """Read literal CAD constants without importing LeRobot or any hardware SDK."""
    values = {}
    for node in ast.parse(Path(path).read_text(encoding="utf-8")).body:
        targets = node.targets if isinstance(node, ast.Assign) else [node.target] if isinstance(node, ast.AnnAssign) else []
        for target in targets:
            if isinstance(target, ast.Name) and target.id in ("TRACKER_TO_EE_POS_M", "TRACKER_TO_EE_QUAT_WXYZ", "APPLY_G_REBASE"):
                values[target.id] = ast.literal_eval(node.value)
    if values.get("APPLY_G_REBASE") is not False:
        raise ValueError("CAD source must explicitly use APPLY_G_REBASE=False; otherwise provide cad_T_tracker_tcp in the runtime convention")
    t = np.eye(4)
    t[:3, 3] = values["TRACKER_TO_EE_POS_M"][side]
    q = np.asarray(values["TRACKER_TO_EE_QUAT_WXYZ"][side], dtype=float)
    t[:3, :3] = Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()
    return matrix(t)
