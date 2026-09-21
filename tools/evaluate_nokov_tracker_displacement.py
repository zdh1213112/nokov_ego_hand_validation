#!/usr/bin/env python3
"""Export displacement of the two NOKOV Tracker rigid bodies.

The calculation intentionally uses only NOKOV rigid-body positions.  Each rigid
body is zeroed at its first valid sample, so the reported displacement is
independent of PICO data, clock synchronization, axis mapping, and mount
extrinsics.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any


DEFAULT_BODIES = ("pico_tracker_left", "pico_tracker_right")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--input-csv", type=Path)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument(
        "--rigid-body", action="append", dest="rigid_bodies",
        help="rigid-body name to export; repeat (default: left and right Tracker)",
    )
    return parser.parse_args()


def finite_xyz(row: dict[str, str]) -> bool:
    try:
        return all(math.isfinite(float(row[key])) for key in ("x_mm", "y_mm", "z_mm"))
    except (KeyError, TypeError, ValueError):
        return False


def read_rows(path: Path, bodies: list[str]) -> dict[str, list[dict[str, str]]]:
    rows_by_body: dict[str, list[dict[str, str]]] = defaultdict(list)
    # Nokov CSVs written by the SDK may start with an UTF-8 BOM.
    with path.open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            name = row.get("rigid_body_name", "")
            if name in bodies and row.get("valid_numeric", "1") == "1" and finite_xyz(row):
                rows_by_body[name].append(row)
    for name in bodies:
        rows_by_body[name].sort(key=lambda row: (int(row["device_timestamp_raw"]), int(row["frame_no"])))
        if not rows_by_body[name]:
            raise ValueError(f"no valid samples found for rigid body {name!r}")
    return rows_by_body


def body_samples(name: str, rows: list[dict[str, str]]) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    first = rows[0]
    x0, y0, z0 = (float(first[key]) for key in ("x_mm", "y_mm", "z_mm"))
    t0 = int(first["device_timestamp_raw"])
    output: list[dict[str, Any]] = []
    path_length = 0.0
    previous_xyz: tuple[float, float, float] | None = None
    previous_t: int | None = None
    for index, row in enumerate(rows):
        timestamp = int(row["device_timestamp_raw"])
        xyz = tuple(float(row[key]) for key in ("x_mm", "y_mm", "z_mm"))
        dx, dy, dz = xyz[0] - x0, xyz[1] - y0, xyz[2] - z0
        displacement = math.sqrt(dx * dx + dy * dy + dz * dz)
        if previous_xyz is None:
            step_dx = step_dy = step_dz = step_distance = 0.0
            dt_s = 0.0
        else:
            step_dx = xyz[0] - previous_xyz[0]
            step_dy = xyz[1] - previous_xyz[1]
            step_dz = xyz[2] - previous_xyz[2]
            step_distance = math.sqrt(step_dx * step_dx + step_dy * step_dy + step_dz * step_dz)
            dt_s = (timestamp - previous_t) / 1000.0
            path_length += step_distance
        output.append({
            "sample_index": index,
            "frame_no": int(row["frame_no"]),
            "device_timestamp_raw": timestamp,
            "time_from_start_s": (timestamp - t0) / 1000.0,
            "rigid_body_name": name,
            "x_mm": xyz[0], "y_mm": xyz[1], "z_mm": xyz[2],
            "initial_x_mm": x0, "initial_y_mm": y0, "initial_z_mm": z0,
            "dx_mm": dx, "dy_mm": dy, "dz_mm": dz,
            "displacement_magnitude_mm": displacement,
            "step_dx_mm": step_dx, "step_dy_mm": step_dy, "step_dz_mm": step_dz,
            "step_displacement_mm": step_distance,
            "dt_s": dt_s,
        })
        previous_xyz, previous_t = xyz, timestamp
    last = output[-1]
    summary = {
        "rigid_body_name": name,
        "sample_count": len(output),
        "start_device_timestamp_raw": t0,
        "end_device_timestamp_raw": last["device_timestamp_raw"],
        "duration_s": last["time_from_start_s"],
        "initial_position_mm": [x0, y0, z0],
        "final_position_mm": [last["x_mm"], last["y_mm"], last["z_mm"]],
        "net_displacement_xyz_mm": [last["dx_mm"], last["dy_mm"], last["dz_mm"]],
        "net_displacement_magnitude_mm": last["displacement_magnitude_mm"],
        "maximum_displacement_magnitude_mm": max(item["displacement_magnitude_mm"] for item in output),
        "path_length_mm": path_length,
    }
    return output, summary


def write_plot(samples: dict[str, list[dict[str, Any]]], path: Path) -> None:
    import matplotlib.pyplot as plt

    colors = {"pico_tracker_left": "tab:blue", "pico_tracker_right": "tab:orange"}
    labels = {"pico_tracker_left": "left Tracker", "pico_tracker_right": "right Tracker"}
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True, constrained_layout=True)
    panels = [
        ("displacement_magnitude_mm", "Displacement magnitude (mm)"),
        ("dx_mm", "ΔX from first frame (mm)"),
        ("dy_mm", "ΔY from first frame (mm)"),
        ("dz_mm", "ΔZ from first frame (mm)"),
    ]
    for ax, (key, title) in zip(axes.flat, panels):
        for name, rows in samples.items():
            ax.plot(
                [row["time_from_start_s"] for row in rows],
                [row[key] for row in rows],
                color=colors.get(name), label=labels.get(name, name), linewidth=1.0,
            )
        ax.set_title(title)
        ax.set_ylabel("mm")
        ax.grid(True, alpha=0.3)
    axes[1, 0].set_xlabel("NOKOV device time from first frame (s)")
    axes[1, 1].set_xlabel("NOKOV device time from first frame (s)")
    axes[0, 0].legend()
    fig.suptitle("NOKOV Tracker rigid-body displacement in NOKOV world")
    fig.savefig(path, dpi=160)
    plt.close(fig)


def write_report(path: Path, session: Path, csv_path: Path, summaries: list[dict[str, Any]]) -> None:
    lines = [
        "# NOKOV Tracker 刚体位移输出",
        "",
        f"- 数据集：`{session}`",
        f"- 原始数据：`{csv_path}`",
        "- 坐标系：NOKOV 世界坐标系；位置单位：mm。",
        "- 零点：每个刚体各自的首个有效帧。",
        "- 未使用 PICO 数据、时间同步、轴向映射、安装外参或 TCP 转换。",
        "- `net_displacement_*` 是首帧到当前末帧的净位移；`path_length_mm` 是逐帧步进位移的累加。",
        "",
        "| 刚体 | 帧数 | 时长(s) | 首帧位置(mm) | 末帧位置(mm) | 净位移 XYZ(mm) | 净位移模长(mm) | 最大位移模长(mm) | 轨迹长度(mm) |",
        "|---|---:|---:|---|---|---|---:|---:|---:|",
    ]
    for item in summaries:
        fmt = lambda values: "(" + ", ".join(f"{float(value):.3f}" for value in values) + ")"
        lines.append(
            f"| {item['rigid_body_name']} | {item['sample_count']} | {item['duration_s']:.3f} | "
            f"{fmt(item['initial_position_mm'])} | {fmt(item['final_position_mm'])} | "
            f"{fmt(item['net_displacement_xyz_mm'])} | {item['net_displacement_magnitude_mm']:.3f} | "
            f"{item['maximum_displacement_magnitude_mm']:.3f} | {item['path_length_mm']:.3f} |"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    args = parse_args()
    session = args.session_dir.resolve()
    csv_path = (args.input_csv or session / "nokov" / "nokov_rigid_bodies.csv").resolve()
    output = (args.output_dir or session / "evaluation" / "nokov_tracker_displacement").resolve()
    output.mkdir(parents=True, exist_ok=True)
    bodies = args.rigid_bodies or list(DEFAULT_BODIES)
    rows_by_body = read_rows(csv_path, bodies)
    samples: dict[str, list[dict[str, Any]]] = {}
    summaries: list[dict[str, Any]] = []
    for name in bodies:
        body_rows, summary = body_samples(name, rows_by_body[name])
        samples[name] = body_rows
        summaries.append(summary)

    fields = list(samples[bodies[0]][0].keys())
    csv_out = output / "nokov_tracker_world_displacements.csv"
    with csv_out.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for name in bodies:
            writer.writerows(samples[name])
    summary_out = {
        "schema": "nokov_tracker_world_displacement_v1",
        "session_dir": str(session),
        "source_csv": str(csv_path),
        "coordinate_frame": "NOKOV world",
        "position_unit": "mm",
        "zero_definition": "first valid sample of each rigid body",
        "bodies": summaries,
    }
    (output / "summary.json").write_text(json.dumps(summary_out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    write_report(output / "report.md", session, csv_path, summaries)
    try:
        write_plot(samples, output / "nokov_tracker_world_displacement.png")
    except ImportError as exc:
        print(f"warning: plot skipped because matplotlib is unavailable: {exc}")
    print(json.dumps({"output_dir": str(output), "summary": summaries}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
