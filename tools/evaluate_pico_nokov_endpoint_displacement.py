#!/usr/bin/env python3
"""Compare PICO and NOKOV start-to-end displacement magnitudes.

This diagnostic is intended for recordings with stationary plateaus at the
beginning and end.  It uses the common host ``perf_counter`` interval and the
median position in each plateau.  No world-axis mapping or mount extrinsic is
required for the displacement magnitude, but rotations can make different
PICO/NOKOV measurement origins follow different arcs.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import unicodedata
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass
class Series:
    label: str
    host_s: np.ndarray
    position_mm: np.ndarray
    quaternion_xyzw: np.ndarray


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument(
        "--pair", action="append", required=True,
        help="repeat NAME,PICO_SERIAL,NOKOV_RIGID for left/right Tracker",
    )
    parser.add_argument("--head-rigid", default="pico_hmd")
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument("--window-s", type=float, default=0.5)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument(
        "--print-json", action="store_true",
        help="print the full result JSON instead of the compact terminal table",
    )
    return parser.parse_args()


def parse_pairs(values: list[str]) -> list[tuple[str, str, str]]:
    result: list[tuple[str, str, str]] = []
    names: set[str] = set()
    for value in values:
        fields = tuple(part.strip() for part in value.split(","))
        if len(fields) != 3 or not all(fields):
            raise ValueError(f"invalid --pair {value!r}; expected NAME,PICO_SERIAL,NOKOV_RIGID")
        name, serial, rigid = fields
        if name in names:
            raise ValueError(f"duplicate pair name {name!r}")
        names.add(name)
        result.append((name, serial, rigid))
    return result


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def series_from_rows(
    rows: list[dict[str, str]], *, label: str, host_field: str,
    position_fields: tuple[str, str, str], position_scale: float,
) -> Series:
    valid: list[dict[str, str]] = []
    for row in rows:
        if row.get("valid_numeric", "1") != "1":
            continue
        try:
            values = [float(row[key]) for key in (*position_fields, "qx", "qy", "qz", "qw")]
            host = int(row[host_field])
        except (KeyError, TypeError, ValueError):
            continue
        if host > 0 and all(math.isfinite(value) for value in values):
            valid.append(row)
    if len(valid) < 3:
        raise ValueError(f"{label}: fewer than three valid samples")
    valid.sort(key=lambda row: int(row[host_field]))
    host_s = np.asarray([int(row[host_field]) for row in valid], dtype=np.float64) * 1e-9
    position = np.asarray(
        [[float(row[key]) for key in position_fields] for row in valid], dtype=np.float64,
    ) * position_scale
    quaternion = np.asarray(
        [[float(row[key]) for key in ("qx", "qy", "qz", "qw")] for row in valid],
        dtype=np.float64,
    )
    quaternion /= np.linalg.norm(quaternion, axis=1, keepdims=True)
    return Series(label, host_s, position, quaternion)


def plateau_pose(series: Series, lo: float, hi: float) -> tuple[np.ndarray, Rotation, int]:
    keep = (series.host_s >= lo) & (series.host_s <= hi)
    count = int(np.count_nonzero(keep))
    if count < 3:
        raise ValueError(f"{series.label}: only {count} samples in plateau [{lo}, {hi}]")
    position = np.median(series.position_mm[keep], axis=0)
    rotation = Rotation.from_quat(series.quaternion_xyzw[keep]).mean()
    return position, rotation, count


def motion_summary(series: Series, common_start: float, common_end: float, window_s: float) -> dict[str, Any]:
    start_position, start_rotation, start_count = plateau_pose(
        series, common_start, common_start + window_s,
    )
    end_position, end_rotation, end_count = plateau_pose(
        series, common_end - window_s, common_end,
    )
    vector = end_position - start_position
    rotation_deg = float(np.degrees((start_rotation.inv() * end_rotation).magnitude()))
    all_steps = np.linalg.norm(np.diff(series.position_mm, axis=0), axis=1)
    step_keep = (
        (series.host_s[:-1] >= common_start)
        & (series.host_s[1:] <= common_end)
    )
    step_indexes = np.flatnonzero(step_keep)
    if not len(step_indexes):
        raise ValueError(f"{series.label}: no consecutive samples in common interval")
    maximum_step_index = int(step_indexes[np.argmax(all_steps[step_indexes])])
    return {
        "sample_count": int(len(series.host_s)),
        "start_plateau_sample_count": start_count,
        "end_plateau_sample_count": end_count,
        "start_position_mm": start_position.tolist(),
        "end_position_mm": end_position.tolist(),
        "displacement_xyz_in_native_axes_mm": vector.tolist(),
        "displacement_magnitude_mm": float(np.linalg.norm(vector)),
        "rotation_change_deg": rotation_deg,
        "maximum_single_step_mm": float(all_steps[maximum_step_index]),
        "maximum_step_time_from_common_start_s": float(
            series.host_s[maximum_step_index] - common_start
        ),
    }


def comparison(name: str, pico: Series, nokov: Series, start: float, end: float, window_s: float) -> dict[str, Any]:
    pico_summary = motion_summary(pico, start, end, window_s)
    nokov_summary = motion_summary(nokov, start, end, window_s)
    pico_distance = pico_summary["displacement_magnitude_mm"]
    nokov_distance = nokov_summary["displacement_magnitude_mm"]
    signed = pico_distance - nokov_distance
    rotation_signed = pico_summary["rotation_change_deg"] - nokov_summary["rotation_change_deg"]
    warnings: list[str] = []
    if pico_summary["maximum_single_step_mm"] > 20.0:
        warnings.append("PICO maximum single-frame step exceeds 20 mm; tracking jump suspected")
    if nokov_summary["rotation_change_deg"] > 2.0:
        warnings.append(
            "NOKOV rotation exceeds 2 deg; displacement difference may contain mount-origin lever-arm error"
        )
    if nokov_distance < 5.0:
        warnings.append(
            "NOKOV displacement is below 5 mm; relative percentage error is not meaningful"
        )
    return {
        "name": name,
        "pico": pico_summary,
        "nokov": nokov_summary,
        "signed_magnitude_error_mm": signed,
        "absolute_magnitude_error_mm": abs(signed),
        "relative_absolute_error_percent": (
            abs(signed) / nokov_distance * 100.0 if nokov_distance >= 5.0 else None
        ),
        "signed_rotation_increment_error_deg": rotation_signed,
        "absolute_rotation_increment_error_deg": abs(rotation_signed),
        "relative_rotation_increment_error_percent": (
            abs(rotation_signed) / nokov_summary["rotation_change_deg"] * 100.0
            if nokov_summary["rotation_change_deg"] >= 1.0 else None
        ),
        "warnings": warnings,
    }


def write_csv(path: Path, results: list[dict[str, Any]]) -> None:
    fields = [
        "name", "nokov_displacement_mm", "pico_displacement_mm",
        "signed_error_mm", "absolute_error_mm", "relative_absolute_error_percent",
        "nokov_rotation_change_deg", "pico_rotation_change_deg",
        "pico_maximum_single_step_mm", "warnings",
        "signed_rotation_increment_error_deg", "absolute_rotation_increment_error_deg",
        "relative_rotation_increment_error_percent",
    ]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for item in results:
            writer.writerow({
                "name": item["name"],
                "nokov_displacement_mm": item["nokov"]["displacement_magnitude_mm"],
                "pico_displacement_mm": item["pico"]["displacement_magnitude_mm"],
                "signed_error_mm": item["signed_magnitude_error_mm"],
                "absolute_error_mm": item["absolute_magnitude_error_mm"],
                "relative_absolute_error_percent": item["relative_absolute_error_percent"],
                "nokov_rotation_change_deg": item["nokov"]["rotation_change_deg"],
                "pico_rotation_change_deg": item["pico"]["rotation_change_deg"],
                "pico_maximum_single_step_mm": item["pico"]["maximum_single_step_mm"],
                "warnings": "; ".join(item["warnings"]),
                "signed_rotation_increment_error_deg": item["signed_rotation_increment_error_deg"],
                "absolute_rotation_increment_error_deg": item["absolute_rotation_increment_error_deg"],
                "relative_rotation_increment_error_percent": item["relative_rotation_increment_error_percent"],
            })


def display_width(value: str) -> int:
    return sum(2 if unicodedata.east_asian_width(char) in {"W", "F"} else 1 for char in value)


def pad_cell(value: str, width: int, *, right: bool = False) -> str:
    padding = max(0, width - display_width(value))
    return (" " * padding + value) if right else (value + " " * padding)


def compact_table(results: list[dict[str, Any]]) -> str:
    labels = {"left": "左 Tracker", "right": "右 Tracker", "head": "头显"}
    headers = ["对象", "NOKOV位移", "PICO位移", "有符号差值", "绝对差值", "相对误差"]
    rows: list[list[str]] = []
    for item in results:
        relative = item["relative_absolute_error_percent"]
        rows.append([
            labels.get(item["name"], item["name"]),
            f"{item['nokov']['displacement_magnitude_mm']:.3f} mm",
            f"{item['pico']['displacement_magnitude_mm']:.3f} mm",
            f"{item['signed_magnitude_error_mm']:+.3f} mm",
            f"{item['absolute_magnitude_error_mm']:.3f} mm",
            "—" if relative is None else f"{relative:.2f}%",
        ])
    widths = [max(display_width(header), *(display_width(row[index]) for row in rows)) for index, header in enumerate(headers)]
    separator = "  ".join("━" * width for width in widths)
    output = [
        "  ".join(pad_cell(value, widths[index], right=index > 0) for index, value in enumerate(headers)),
        separator,
    ]
    for row_index, row in enumerate(rows):
        output.append(
            "  ".join(pad_cell(value, widths[index], right=index > 0) for index, value in enumerate(row))
        )
        if row_index + 1 < len(rows):
            output.append("  ".join("─" * width for width in widths))
    return "\n".join(output)


def head_increment_table(results: list[dict[str, Any]]) -> str:
    head = next(item for item in results if item["name"] == "head")
    rows = [
        [
            "平移模长",
            f"{head['nokov']['displacement_magnitude_mm']:.3f} mm",
            f"{head['pico']['displacement_magnitude_mm']:.3f} mm",
            f"{head['signed_magnitude_error_mm']:+.3f} mm",
            f"{head['absolute_magnitude_error_mm']:.3f} mm",
            (
                "—" if head["relative_absolute_error_percent"] is None
                else f"{head['relative_absolute_error_percent']:.2f}%"
            ),
        ],
        [
            "旋转角",
            f"{head['nokov']['rotation_change_deg']:.3f}°",
            f"{head['pico']['rotation_change_deg']:.3f}°",
            f"{head['signed_rotation_increment_error_deg']:+.3f}°",
            f"{head['absolute_rotation_increment_error_deg']:.3f}°",
            (
                "—" if head["relative_rotation_increment_error_percent"] is None
                else f"{head['relative_rotation_increment_error_percent']:.2f}%"
            ),
        ],
    ]
    headers = ["头显增量", "NOKOV", "PICO", "有符号差值", "绝对差值", "相对误差"]
    widths = [max(display_width(header), *(display_width(row[index]) for row in rows)) for index, header in enumerate(headers)]
    lines = [
        "  ".join(pad_cell(value, widths[index], right=index > 0) for index, value in enumerate(headers)),
        "  ".join("━" * width for width in widths),
    ]
    for row_index, row in enumerate(rows):
        lines.append(
            "  ".join(pad_cell(value, widths[index], right=index > 0) for index, value in enumerate(row))
        )
        if row_index + 1 < len(rows):
            lines.append("  ".join("─" * width for width in widths))
    return "\n".join(lines)


def write_report(path: Path, report: dict[str, Any]) -> None:
    lines = [
        "# PICO—NOKOV 首末稳定段位移模长对比",
        "",
        f"- session：`{report['session_dir']}`",
        f"- 共同主机时钟区间：{report['common_interval_s']:.3f} s",
        f"- 首末稳定窗口：各 {report['plateau_window_s']:.3f} s，位置取中位数。",
        "- 该结果是主机接收时钟诊断，不替代通过质量门的设备时间同步。",
        "- 位移模长不需要世界轴向映射；存在旋转时仍可能包含不同测量原点的杠杆臂误差。",
        "",
        "| 对象 | NOKOV位移(mm) | PICO位移(mm) | 有符号差(mm) | 绝对差(mm) | 相对绝对误差 | NOKOV旋转 | PICO旋转 | PICO最大单步 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for item in report["results"]:
        relative = item["relative_absolute_error_percent"]
        relative_text = "—" if relative is None else f"{relative:.2f}%"
        lines.append(
            f"| {item['name']} | {item['nokov']['displacement_magnitude_mm']:.3f} | "
            f"{item['pico']['displacement_magnitude_mm']:.3f} | "
            f"{item['signed_magnitude_error_mm']:.3f} | {item['absolute_magnitude_error_mm']:.3f} | "
            f"{relative_text} | {item['nokov']['rotation_change_deg']:.3f}° | "
            f"{item['pico']['rotation_change_deg']:.3f}° | "
            f"{item['pico']['maximum_single_step_mm']:.3f} mm |"
        )
    warnings = [
        f"- {item['name']}：{warning}"
        for item in report["results"] for warning in item["warnings"]
    ]
    if warnings:
        lines.extend(["", "## 诊断提示", "", *warnings])
    lines.extend([
        "",
        "## 头显运动增量差值",
        "",
        "```text",
        head_increment_table(report["results"]),
        "```",
    ])
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    args = parse_args()
    if args.window_s <= 0:
        raise ValueError("--window-s must be positive")
    session = args.session_dir.resolve()
    pico_tracker_path = session / "pico" / "pico_tracker_poses.csv"
    pico_head_path = session / "pico" / "pico_head_poses.csv"
    nokov_path = (args.nokov_rigid_body_csv or session / "nokov" / "nokov_rigid_bodies.csv").resolve()
    output = (args.output_dir or session / "evaluation" / "pico_nokov_endpoint_displacement").resolve()
    output.mkdir(parents=True, exist_ok=True)

    pairs = parse_pairs(args.pair)
    pico_tracker_rows = read_csv(pico_tracker_path)
    pico_head_rows = read_csv(pico_head_path)
    nokov_rows = read_csv(nokov_path)
    selected: list[tuple[str, Series, Series]] = []
    for name, serial, rigid in pairs:
        pico_rows = [row for row in pico_tracker_rows if row.get("tracker_serial") == serial]
        rigid_rows = [row for row in nokov_rows if row.get("rigid_body_name") == rigid]
        selected.append((
            name,
            series_from_rows(
                pico_rows, label=f"PICO {name}", host_field="host_receive_perf_ns",
                position_fields=("x_m", "y_m", "z_m"), position_scale=1000.0,
            ),
            series_from_rows(
                rigid_rows, label=f"NOKOV {name}", host_field="receive_perf_ns",
                position_fields=("x_mm", "y_mm", "z_mm"), position_scale=1.0,
            ),
        ))
    head_rows = [row for row in nokov_rows if row.get("rigid_body_name") == args.head_rigid]
    selected.append((
        "head",
        series_from_rows(
            pico_head_rows, label="PICO head", host_field="host_receive_perf_ns",
            position_fields=("x_m", "y_m", "z_m"), position_scale=1000.0,
        ),
        series_from_rows(
            head_rows, label="NOKOV head", host_field="receive_perf_ns",
            position_fields=("x_mm", "y_mm", "z_mm"), position_scale=1.0,
        ),
    ))

    all_series = [series for _, pico, nokov in selected for series in (pico, nokov)]
    common_start = max(series.host_s[0] for series in all_series)
    common_end = min(series.host_s[-1] for series in all_series)
    if common_end - common_start <= 2.0 * args.window_s:
        raise ValueError("common host-clock interval is too short for the requested plateau windows")
    results = [
        comparison(name, pico, nokov, common_start, common_end, args.window_s)
        for name, pico, nokov in selected
    ]
    report = {
        "schema": "pico_nokov_endpoint_displacement_v1",
        "status": "diagnostic",
        "session_dir": str(session),
        "pico_tracker_csv": str(pico_tracker_path),
        "pico_head_csv": str(pico_head_path),
        "nokov_rigid_body_csv": str(nokov_path),
        "time_basis": "common host receive perf_counter interval",
        "common_start_perf_s": common_start,
        "common_end_perf_s": common_end,
        "common_interval_s": common_end - common_start,
        "plateau_window_s": args.window_s,
        "position_estimator": "component-wise median in start/end plateau",
        "results": results,
    }
    (output / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8",
    )
    write_csv(output / "displacement_comparison.csv", results)
    write_report(output / "report.md", report)
    table = compact_table(results)
    head_table = head_increment_table(results)
    (output / "result_table.txt").write_text(table + "\n", encoding="utf-8")
    (output / "head_motion_increment_table.txt").write_text(head_table + "\n", encoding="utf-8")
    if args.print_json:
        print(json.dumps({"output_dir": str(output), "results": results}, ensure_ascii=False, indent=2))
    else:
        print(table)
        print("\n" + head_table)
        print(f"\n结果目录：{output}")


if __name__ == "__main__":
    main()
