#!/usr/bin/env python3
"""Compare frozen SDK and stable-marker references on the same UMI2 poses."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_umi2_nokov import load_tracking, run, summarize, validate_track
from umi2_head import gyro_check, stable_head
from umi2_reference import HANDS, HEAD, load_bodies, load_imu, marker_registration


def read_export(path):
    """Only consume estimated poses. Ignore historical errors and reference speeds."""
    poses = {}
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            key = (r["side"], int(r["timestamp_us"]))
            if key in poses:
                raise ValueError(f"Duplicate pose in CSV for {key}")
            poses[key] = r
    return poses


def exported_track(side, track, poses):
    stamps, exposure, _, _, tag = track
    try:
        rows = [poses[side, int(t)] for t in stamps]
    except KeyError as exc:
        raise ValueError(f"Missing exported pose for {exc}") from exc
    status = np.array([r["status"] for r in rows])
    xyzq = np.array([[float(r[k]) for k in ("tx_m", "ty_m", "tz_m", "qx", "qy", "qz", "qw")]
                     for r in rows if r["status"] != "lost"])
    visual = np.full((len(rows), 4, 4), np.nan)
    valid = status != "lost"
    if len(xyzq):
        visual[valid] = np.eye(4)
        visual[valid, :3, 3] = xyzq[:, :3]
        visual[valid, :3, :3] = Rotation.from_quat(xyzq[:, 3:]).as_matrix()
    return validate_track(side, stamps, exposure, status, visual, tag)


def match(series):
    """Use one common validity mask and the original SDK speed bins for all variants."""
    base = series["sdk"]
    fields = ("side", "frame", "timestamp_us", "exposure_timestamp_us", "status")
    if any(len(rows) != len(base) for rows in series.values()):
        raise ValueError("Unequal trajectory lengths")
    common = {name: [] for name in series}
    for index, group in enumerate(zip(*series.values())):
        if any(len({r[k] for r in group}) != 1 for k in fields):
            raise ValueError("Mismatched pose identity, time or status")
        valid = all(r["reference_valid"] for r in group)
        speed = base[index]["speed_m_s"]
        for name, row in zip(series, group):
            sample = dict(row, speed_m_s=speed, reference_valid=valid)
            if not valid:
                sample.update(position_mm=None, rotation_deg=None)
            common[name].append(sample)
    return common


def statistics(series):
    output = {}
    for name, rows in series.items():
        metrics = summarize(rows)
        metrics["within_3mm"] = sum(r["position_mm"] is not None and r["position_mm"] <= 3 for r in rows)
        metrics["sides"] = {s: summarize([r for r in rows if r["side"] == s]) for s in HANDS}
        output[name] = metrics
    return output


def check_interval(intervals, start, end):
    if any(start <= b and a <= end for a, b in intervals):
        raise ValueError("Calibration and test intervals must be disjoint. Do not repeat takes.")
    intervals.append((start, end))


def report(data):
    def fmt(x):
        return "—" if x is None else f"{x:.3f}"

    lines = ["# UMI2 与 Nokov 在 cam_0 下的精度对照", "",
             "仅统计测试段。左右爪各计一个位姿，缺失和任一方案动捕无效的样本不计入误差。"
             "高速组固定按 SDK 参考速度大于 0.5 m/s 选取。结果反映同一轨迹与不同参考的差异。", "",
             "| 测试段 | 方案 | 有效 | 缺失 | 共同参考无效 | 均值 mm | P95 mm | 旋转均值 ° | 高速数 | 高速均值 mm | ≤3 mm 数 |",
             "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for label, modes in [(x["take"], x["matched"]) for x in data["tests"]] + [("合计", data["combined"])]:
        for name, m in modes.items():
            all_poses, fast = m["all"], m["fast"]
            pos = all_poses.get("position_mm", {})
            rot = all_poses.get("rotation_deg", {})
            speed_pos = fast.get("position_mm", {})
            lines.append(f"| {label} | {name} | {all_poses['count']} | {m['lost']} | {m['invalid_reference']} "
                         f"| {fmt(pos.get('mean'))} | {fmt(pos.get('p95'))} | {fmt(rot.get('mean'))} "
                         f"| {fast['count']} | {fmt(speed_pos.get('mean'))} | {m['within_3mm']} |")
    lines += ["", "## 头部旋转与陀螺仪积分的差异", "",
              "两组使用同一 SDK 时差和头部外参。短时角增量只能辅助检验旋转一致性。", "",
              "| 测试段 | 时差修正 ms | 点数变化次数 | 变化时均值 °（SDK → 固定点） | 全段 P95 °（SDK → 固定点） |",
              "|---|---:|---:|---:|---:|"]
    for test in data["tests"]:
        g = test["gyro"]
        lines.append(f"| {test['take']} | {fmt(test['applied_ms'])} | {g['switches']} "
                     f"| {fmt(g['sdk']['switch_mean_deg'])} → {fmt(g['stable']['switch_mean_deg'])} "
                     f"| {fmt(g['sdk']['all_p95_deg'])} → {fmt(g['stable']['all_p95_deg'])} |")
    return "\n".join(lines)+"\n"


def compare(args):
    modes = ["sdk"]
    if args.ablation:
        if args.sdk_head_mount:
            modes.append("joint")
        modes.append("stable")
    modes.append("stable_clock")
    if args.output.exists() and any(args.output.iterdir()):
        raise ValueError("Use a new or empty comparison output directory")
    exported = read_export(args.filtered_csv) if args.filtered_csv else None
    totals = {name: [] for name in modes}
    intervals, frozen = [], {}
    data = dict(calibration={}, tests=[])
    for index, (tracking, ego, nokov) in enumerate([args.calibrate, *args.test]):
        fitting = index == 0
        label = "calibration" if fitting else f"test_{index:02d}"
        print(label, ego.name, flush=True)
        tracks = {s: load_tracking(tracking, s, args.exposure_offset_us, "raw" if fitting else "filtered")
                  for s in HANDS}
        if not fitting and exported is not None:
            tracks = {s: exported_track(s, track, exported) for s, track in tracks.items()}
        stamps = tracks["left"][0]
        check_interval(intervals, stamps[0], stamps[-1])
        head_rows = []
        bodies, templates = load_bodies(nokov, head_rows=head_rows)
        imu = load_imu(ego, stamps)
        series, clocks = {}, {}
        for name in modes:
            mount = args.sdk_head_mount if fitting and name == "sdk" else None
            calibration = args.output/name/"calibration/calibration.json"
            if not fitting and hashlib.sha256(calibration.read_bytes()).hexdigest() != data["calibration"][name]:
                raise ValueError("Calibration changed during evaluation")
            options = argparse.Namespace(tracking=tracking, ego=ego, nokov=nokov, clock=None,
                                         calibration=None if fitting else calibration,
                                         fit_mounts=fitting and mount is None, head_mount=mount,
                                         head_reference="stable" if fitting and name.startswith("stable") else None,
                                         vector_clock=fitting and name == "stable_clock",
                                         stream="filtered", filtered_csv=args.filtered_csv,
                                         output=args.output/name/label)
            result, series[name], clocks[name] = run(options, reference=(bodies, templates, head_rows, imu),
                                                    tracks=tracks, quiet=True)
            if fitting:
                frozen[name] = result
                data["calibration"][name] = hashlib.sha256(calibration.read_bytes()).hexdigest()
        if fitting:
            continue
        common = match(series)
        for name in modes:
            totals[name].extend(common[name])
        template = frozen["sdk"]["templates_mm"][HEAD]
        stable, _ = stable_head(head_rows, template)
        correction, _ = marker_registration(template, templates[HEAD])
        gyro = gyro_check(imu, bodies[HEAD], stable, head_rows, frozen["sdk"]["head_from_cam"],
                          correction, clocks["sdk"]["head_clock"]["full"]["offset_ms"])
        data["tests"].append(dict(take=ego.name, directory=label, matched=statistics(common), gyro=gyro,
                                  invalid_by_mode={k: sum(not r["reference_valid"] for r in v)
                                                   for k, v in series.items()},
                                  applied_ms=clocks["stable_clock"]["vector_check"]["applied_ms"]))
    data["combined"] = statistics(totals)
    (args.output/"comparison.json").write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
    (args.output/"report.md").write_text(report(data), encoding="utf-8")
    print(args.output/"report.md")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    take = dict(nargs=3, type=Path, required=True, metavar=("TRACKING", "EGO", "NOKOV"))
    parser.add_argument("--calibrate", **take)
    parser.add_argument("--test", action="append", help="Repeat for disjoint test recordings", **take)
    parser.add_argument("--sdk-head-mount", type=Path, help="Existing SDK head mount for the baseline only")
    parser.add_argument("--ablation", action="store_true", help="Also isolate mount and marker effects")
    parser.add_argument("--filtered-csv", type=Path, help="Optional archived filtered poses keyed by side and timestamp")
    parser.add_argument("--exposure-offset-us", type=int)
    parser.add_argument("--output", type=Path, required=True)
    compare(parser.parse_args())


if __name__ == "__main__":
    main()
