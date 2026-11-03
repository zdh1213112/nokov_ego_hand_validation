#!/usr/bin/env python3
"""Calibrate a closed-gripper TCP from labelled, raw PICO/NOKOV captures."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import average_transforms, inverse_transform, pose_errors
from tcp_calibration_io import (
    DEFAULT_QUALITY, extract_interval, load_nokov, load_pico, parse_intervals,
    quality_options, read_cad_python,
)
from tcp_pivot_core import (
    compare_with_cad, fit_mounts, matrix, pivot_calibrate, pose_record,
    rotation_from_named_axes, tcp_from_body, translation_axis_in_body,
)


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def write_csv(path, rows):
    if not rows:
        return
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with Path(path).open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def metrics(values):
    a = np.asarray(values, dtype=float)
    return {"count": len(a), "rmse": float(np.sqrt(np.mean(a ** 2))),
            "p95": float(np.percentile(a, 95)), "max": float(a.max())} if len(a) else {"count": 0}


def file_record(path):
    p = Path(path).resolve()
    return {"path": str(p), "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}


def template_config():
    return {
        "schema": "tcp_tip_config_v1", "synthetic_only": False,
        "same_host_clock": True,
        "tcp_definition": "",
        "axis_definition": "",
        "cad_same_tcp_definition": False,
        "cad_source_python": "/home/zdh/xense-taccap-lerobot_zdh/src/lerobot/robots/taccap_gripper/ee_transform.py",
        "mount_json": None, "mount_installation_confirmed": False,
        "pairs": {
            "left": {"serial": "PC2310MLL6151677G", "rigid_body": "pico_tracker_left"},
            "right": {"serial": "PC2310MLL6151686G", "rigid_body": "pico_tracker_right"},
        },
        "quality": DEFAULT_QUALITY.copy(),
        "validation_limits": {},
    }


def resolve(base, value):
    return (base / value).resolve()


def audit_stream(stream, side, source):
    return [{"side": side, "source": source, "row_index": i,
             "host_perf_ns": int(stream.host_ns[i]), "device_timestamp_ns": int(stream.device_ns[i]),
             "frame_or_sample": row.get("frame_no", row.get("sample_index", "")),
             "good": int(not stream.reasons[i]), "reasons": ";".join(sorted(stream.reasons[i])),
             **stream.diagnostics[i]} for i, row in enumerate(stream.rows)]


def pipeline(session, config, config_base, output):
    if config.get("schema") != "tcp_tip_config_v1":
        raise ValueError("unsupported TCP configuration schema")
    if config.get("same_host_clock") is not True:
        raise ValueError("this plateau workflow requires PICO, NOKOV and events recorded on one host")
    if not str(config.get("tcp_definition", "")).strip():
        raise ValueError("fill tcp_definition with the physical closed-tip reference before calibration")
    pairs = config["pairs"]
    if not pairs or set(pairs) - {"left", "right"}:
        raise ValueError("pairs must select left and/or right")
    if len({p["serial"] for p in pairs.values()}) != len(pairs) or len({p["rigid_body"] for p in pairs.values()}) != len(pairs):
        raise ValueError("each side must have its own serial and rigid body")
    q = quality_options(config.get("quality", {}))
    files = [session / p for p in ("nokov/events.csv", "nokov/nokov_rigid_bodies.csv",
                                   "nokov/nokov_rigid_body_markers.csv", "pico/pico_tracker_poses.csv")]
    synthetic_only = bool(config.get("synthetic_only", False))
    for folder in ("pico", "nokov"):
        metadata = session / folder / "capture_metadata.json"
        if metadata.exists():
            synthetic_only |= bool(json.loads(metadata.read_text(encoding="utf-8-sig")).get("synthetic_only", False))
            files.append(metadata)
    intervals = parse_intervals(files[0])
    write_json(output / "resolved_config.json", config)
    interval_audit, frame_audit, data, templates = [], [], {}, {}
    for side, pair in pairs.items():
        own = [iv for iv in intervals if iv.side == side]
        if not own:
            raise ValueError(f"{side}: no labelled intervals; remove this side from pairs for a single-side run")
        n, templates[side] = load_nokov(files[1], files[2], pair["rigid_body"], intervals,
                                       side, q, pair.get("marker_template_body_mm"))
        p = load_pico(files[3], pair["serial"], q, side)
        frame_audit.extend(audit_stream(n, side, "nokov"))
        frame_audit.extend(audit_stream(p, side, "pico"))
        items = []
        for iv in own:
            audit = {**asdict(iv), "status": "accepted", "reason": ""}
            try:
                item = {"interval": iv, "nokov": extract_interval(n, iv, q, stable=iv.kind != "axis")}
                if iv.kind == "mount":
                    item["pico"] = extract_interval(p, iv, q, stable=True, pico=True)
                elif iv.kind == "pivot" and iv.role == "check":
                    # A poor PICO check does not invalidate an independent Nokov
                    # tip check. Preserve it as unavailable, never as zero error.
                    try:
                        item["pico"] = extract_interval(p, iv, q, stable=True, pico=True)
                    except ValueError as exc:
                        item["pico_unavailable"] = str(exc)
                items.append(item)
            except ValueError as exc:
                audit.update(status="rejected", reason=str(exc))
            interval_audit.append(audit)
        data[side] = items
    write_csv(output / "frame_quality.csv", frame_audit)
    write_csv(output / "intervals.csv", interval_audit)
    write_json(output / "marker_templates.json", templates)

    def select(side, kind, role):
        return [i for i in data[side] if i["interval"].kind == kind and i["interval"].role == role]

    y, mounts, mount_diagnostics = None, {}, {}
    mount_source = config.get("mount_json")
    if mount_source:
        mount_path = resolve(config_base, mount_source)
        files.append(mount_path)
        old = json.loads(mount_path.read_text(encoding="utf-8-sig"))
        synthetic_only |= bool(old.get("synthetic_only", False))
        if config.get("mount_installation_confirmed") is not True:
            raise ValueError("imported mounts require mount_installation_confirmed=true for unchanged mounting, rigid definition and Tracker convention")
        for side in pairs:
            record = old["pairs"][side]
            if record.get("pico_tracker_serial", pairs[side]["serial"]) != pairs[side]["serial"] or record.get("nokov_tracker_rigid_body", pairs[side]["rigid_body"]) != pairs[side]["rigid_body"]:
                raise ValueError(f"{side}: imported mount identity mismatch")
            mounts[side] = matrix(record["T_Bs_Ts"]["matrix"])
        world_samples = []
        for side in pairs:
            own = select(side, "mount", "fit")
            if own:
                world_samples.append(average_transforms(np.array([
                    i["nokov"] @ mounts[side] @ inverse_transform(i["pico"]) for i in own])))
        if world_samples:
            y = average_transforms(np.asarray(world_samples))
        mount_diagnostics = {"source": "imported unchanged", "recorded_status": old.get("status"),
                             "world_registration": "labelled mount pose plateaus only; imported session world transform is never reused"}
    else:
        training = {side: (np.array([i["nokov"] for i in select(side, "mount", "fit")]),
                           np.array([i["pico"] for i in select(side, "mount", "fit")])) for side in pairs}
        y, mounts, mount_diagnostics = fit_mounts(training, q["max_condition"])
    result = {
        "schema": "tcp_tip_calibration_v1", "status": "complete",
        "synthetic_only": synthetic_only,
        "transform_convention": "T_A_B maps B into A; translations m; quaternion_wxyz scalar first",
        "tracker_body_convention": "FLU body relabelled by G*T_raw*G^-1, matching runtime tracker.py",
        "time_basis": "same-host receive perf_counter; trimmed static plateaus, not dynamic clock synchronization",
        "tcp_definition": config["tcp_definition"], "axis_definition": config.get("axis_definition", ""),
        "source": {"session_dir": str(session), "inputs": []},
        "T_nokov_pico_world": pose_record(y) if y is not None else None,
        "mount_diagnostics": mount_diagnostics, "pairs": {},
        "acceptance": "not_assessed; validation_limits are optional workflow limits, not a device accuracy certificate",
    }
    checks, candidates, summary = [], {}, []
    limits = config.get("validation_limits", {})
    allowed_limits = {"pivot_check_max_mm", "axis_check_max_deg", "mount_check_max_mm", "mount_check_max_deg"}
    if set(limits) - allowed_limits or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v) or v <= 0 for v in limits.values()):
        raise ValueError("validation_limits must be positive numbers with documented keys")
    for side, pair in pairs.items():
        contacts = select(side, "pivot", "fit")
        if len(contacts) < q["min_pivot_poses"]:
            raise ValueError(f"{side}: only {len(contacts)} accepted pivot orientations; need {q['min_pivot_poses']}")
        pivot = pivot_calibrate(np.array([i["nokov"] for i in contacts]), q["huber_delta_mm"], q["max_condition"])
        u = np.array(pivot["point_local_m"])
        c = np.array(pivot["fixed_point_world_m"])
        axes = [i for i in select(side, "axis", "fit")]
        rotation, directions, axis_details = None, {}, []
        if axes:
            if not str(config.get("axis_definition", "")).strip():
                raise ValueError("fill axis_definition with the physical guide/TCP positive-axis correspondence")
            for item in axes:
                axis, diag = translation_axis_in_body(item["nokov"], q["axis_max_rotation_deg"],
                                                       q["axis_min_span_m"], q["axis_max_lateral_mm"])
                name = item["interval"].axis
                if name in directions:
                    raise ValueError(f"{side}: use one axis fit run per axis; record repeats as check runs")
                directions[name] = axis
                axis_details.append({"label": item["interval"].label, "axis": name, **diag})
            rotation, measured_angle = rotation_from_named_axes(directions, q["axes_orthogonality_deg"])
            axis_details.append({"measured_axes_angle_deg": measured_angle})
        point, full = tcp_from_body(mounts[side], u, rotation)
        z = None
        if full is not None:
            z = np.eye(4)
            z[:3, :3], z[:3, 3] = rotation, u
        cad = None
        if config.get("cad_same_tcp_definition") is True:
            if "cad_T_tracker_tcp" in pair:
                cad = matrix(pair["cad_T_tracker_tcp"])
            else:
                cad_path = resolve(config_base, config["cad_source_python"])
                if cad_path not in files:
                    files.append(cad_path)
                cad = read_cad_python(cad_path, side)
        side_checks = []
        for role in ("fit", "check"):
            for item in select(side, "pivot", role):
                n = item["nokov"]
                e = np.linalg.norm(n[:3, :3] @ u + n[:3, 3] - c) * 1000
                row = {"side": side, "kind": "pivot", "role": role, "label": item["interval"].label,
                       "position_mm": float(e)}
                if role == "check":
                    side_checks.append(row)
                    if "pico" in item and y is not None:
                        predicted = y @ item["pico"]
                        truth_point = n[:3, :3] @ u + n[:3, 3]
                        row["pico_new_tip_error_mm"] = float(np.linalg.norm(predicted[:3, :3] @ point + predicted[:3, 3] - truth_point) * 1000)
                        if full is not None:
                            row["pico_new_orientation_error_deg"] = float(np.degrees(pose_errors((n @ z)[None], (predicted @ full)[None])[1][0]))
                        if cad is not None:
                            row["pico_cad_tip_error_mm"] = float(np.linalg.norm((predicted @ cad)[:3, 3] - truth_point) * 1000)
                            if z is not None:
                                row["pico_cad_orientation_error_deg"] = float(np.degrees(pose_errors((n @ z)[None], (predicted @ cad)[None])[1][0]))
                    elif "pico_unavailable" in item:
                        row["pico_unavailable"] = item["pico_unavailable"]
                checks.append(row)
        mount_checks = []
        for role in ("fit", "check"):
            for item in select(side, "mount", role):
                if y is None:
                    continue
                ep, er = pose_errors((item["nokov"] @ mounts[side])[None], (y @ item["pico"])[None])
                row = {"side": side, "kind": "mount", "role": role, "label": item["interval"].label,
                       "position_mm": float(ep[0] * 1000), "rotation_deg": float(np.degrees(er[0]))}
                checks.append(row)
                if role == "check":
                    mount_checks.append(row)
        axis_checks = []
        for item in select(side, "axis", "check"):
            if rotation is None:
                raise ValueError(f"{side}: direction check provided without direction training")
            axis, diag = translation_axis_in_body(item["nokov"], q["axis_max_rotation_deg"],
                                                  q["axis_min_span_m"], q["axis_max_lateral_mm"])
            name = item["interval"].axis
            angle = float(np.degrees(np.arccos(np.clip(axis @ rotation[:, "xyz".index(name)], -1, 1))))
            row = {"side": side, "kind": "axis", "role": "check", "label": item["interval"].label,
                   "axis": name, "rotation_deg": angle, **diag}
            checks.append(row)
            axis_checks.append(row)
        review = []
        if len(side_checks) < q["min_check_poses"]:
            review.append("insufficient independent pivot check poses")
        if len(mount_checks) < q["min_check_poses"]:
            review.append("insufficient current-session mount checks/world registration")
        if rotation is not None and not set(directions).issubset({r["axis"] for r in axis_checks}):
            review.append("missing independent checks for fitted positive axes")
        if any(r["side"] == side and r["status"] == "rejected" for r in interval_audit):
            review.append("some labelled intervals were rejected; inspect intervals.csv")
        for key, rows, field in (("pivot_check_max_mm", side_checks, "position_mm"),
                                 ("axis_check_max_deg", axis_checks, "rotation_deg"),
                                 ("mount_check_max_mm", mount_checks, "position_mm"),
                                 ("mount_check_max_deg", mount_checks, "rotation_deg")):
            if key in limits and any(r[field] > limits[key] for r in rows):
                review.append(f"{key} exceeded")
        record = {
            "measurement": "full_pose" if full is not None else "position_only",
            "validation_status": "needs_review" if review else "checked",
            "review_reasons": review, "pico_tracker_serial": pair["serial"],
            "nokov_tracker_rigid_body": pair["rigid_body"],
            "T_Bs_Ts": pose_record(mounts[side]), "tip_in_body_m": u.tolist(),
            "translation_m": point.tolist(), "pivot_diagnostics": pivot,
            "fit_contact_labels": [i["interval"].label for i in contacts],
            "check_contact_labels": [r["label"] for r in side_checks],
            "pivot_check_mm": metrics([r["position_mm"] for r in side_checks]),
            "mount_check_position_mm": metrics([r["position_mm"] for r in mount_checks]),
            "mount_check_rotation_deg": metrics([r["rotation_deg"] for r in mount_checks]),
            "axis_check_deg": metrics([r["rotation_deg"] for r in axis_checks]),
            "axis_fit": axis_details,
            "rotation_provenance": "mechanically established positive axis runs" if full is not None else "not measured",
        }
        if full is not None:
            record.update(T_tracker_tcp=pose_record(full), T_body_tcp=pose_record(z))
        if cad is not None:
            record["cad_T_tracker_tcp"] = pose_record(cad)
            record["cad_comparison"] = compare_with_cad(point, full, cad)
        else:
            record["cad_comparison"] = {"status": "not_compared", "reason": "same physical TCP definition not confirmed"}
        result["pairs"][side] = record
        if review:
            result["status"] = "needs_review"
        candidates[f"{side}_tracker_to_ee_pos"] = point.tolist()
        if full is not None:
            candidates[f"{side}_tracker_to_ee_quat"] = record["T_tracker_tcp"]["quaternion_wxyz"]
        summary.append({"side": side, "measurement": record["measurement"], "validation": record["validation_status"],
                        **dict(zip(("x_m", "y_m", "z_m"), point.tolist())),
                        **(dict(zip(("qw", "qx", "qy", "qz"), record["T_tracker_tcp"]["quaternion_wxyz"])) if full is not None else {}),
                        "cad_distance_mm": record["cad_comparison"].get("translation_distance_mm", ""),
                        "cad_angle_deg": record["cad_comparison"].get("rotation_difference_deg", "")})
    result["source"]["inputs"] = [file_record(p) for p in files]
    write_csv(output / "validation.csv", checks)
    write_csv(output / "summary.csv", summary)
    write_json(output / "result.json", result)
    write_json(output / "candidate_overrides.json", {
        "status": result["status"], "synthetic_only": result["synthetic_only"],
        "note": "candidate configuration only; position_only omits quaternion and retains the existing runtime orientation",
        "robot_overrides": candidates})
    write_report(output / "report.md", result, interval_audit)
    return result


def write_report(path, result, intervals):
    lines = ["# 闭合夹爪 TCP 标定结果", "", f"流程状态：`{result['status']}`。", "",
             "合成数据，仅供软件测试。" if result["synthetic_only"] else "来源：带接触/方向标记的原始采集。",
             "", f"TCP 定义：{result['tcp_definition']}", "",
             "标定和验证使用不同的事件片段；主机时间用于停稳平台定位，不代表动态设备同步。",
             "默认只报告测量与重复性；可选门限不等于设备精度合格线。", ""]
    for side, rec in result["pairs"].items():
        lines.extend([f"## {side}", "", f"测量：`{rec['measurement']}`；验证：`{rec['validation_status']}`。", "",
                      f"Tracker 内尖端位置（m）：`{rec['translation_m']}`。", ""])
        if "T_tracker_tcp" in rec:
            lines.extend([f"四元数（qw,qx,qy,qz）：`{rec['T_tracker_tcp']['quaternion_wxyz']}`。", "",
                          "完整 T(Tracker←TCP)：", "", "```text",
                          *[" ".join(f"{v: .9f}" for v in row) for row in rec["T_tracker_tcp"]["matrix"]], "```", ""])
        else:
            lines.extend(["朝向尚未实测；结果不包含完整 TCP 矩阵。", ""])
        lines.extend([f"独立定点检查（mm）：`{rec['pivot_check_mm']}`。", "",
                      f"独立安装位置检查（mm）：`{rec['mount_check_position_mm']}`。", "",
                      f"独立方向检查（°）：`{rec['axis_check_deg']}`。", "",
                      f"CAD 比较：`{rec['cad_comparison']}`。", ""])
        lines.extend([f"- {r}" for r in rec["review_reasons"]])
        lines.append("")
    rejected = Counter(i["side"] for i in intervals if i["status"] == "rejected")
    lines.extend([f"被拒绝的事件段：`{dict(rejected)}`，详见 intervals.csv。", "",
                  "逐帧筛选见 frame_quality.csv；独立验证及旧/新 TCP 对照见 validation.csv。",
                  "候选配置见 candidate_overrides.json；程序未修改运行参数。", ""])
    path.write_text("\n".join(lines), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--init-config", type=Path, help="write a new editable config and exit")
    parser.add_argument("--session-dir", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    if args.init_config:
        try:
            with args.init_config.open("x", encoding="utf-8") as f:
                json.dump(template_config(), f, ensure_ascii=False, indent=2)
                f.write("\n")
        except OSError as exc:
            parser.error(str(exc))
        print(f"Created {args.init_config}; fill tcp_definition and check physical identities before use.")
        return 0
    if args.session_dir is None or args.config is None:
        parser.error("provide --session-dir and --config, or use --init-config")
    session = args.session_dir.resolve()
    output = (args.output_dir or session / "calibration/tcp_tip").resolve()
    try:
        output.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        parser.error("output directory already exists; choose a new directory")
    try:
        config = json.loads(args.config.read_text(encoding="utf-8-sig"))
        result = pipeline(session, config, args.config.resolve().parent, output)
        result["source"]["config"] = file_record(args.config)
        write_json(output / "result.json", result)
    except (ValueError, KeyError, OSError, RuntimeError, TypeError) as exc:
        write_json(output / "failure.json", {"status": "failed", "reason": str(exc)})
        print(f"[FAIL] {exc}; diagnostics: {output}", file=sys.stderr)
        return 2
    print(json.dumps({"status": result["status"], "synthetic_only": result["synthetic_only"],
                      "measurement": {s: p["measurement"] for s, p in result["pairs"].items()},
                      "output": str(output)}, ensure_ascii=False))
    return 0 if result["status"] == "complete" else 3


if __name__ == "__main__":
    raise SystemExit(main())
