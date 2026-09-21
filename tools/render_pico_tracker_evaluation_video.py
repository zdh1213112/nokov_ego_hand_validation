#!/usr/bin/env python3
"""Render an animated PICO/NOKOV world-trajectory comparison from frame metrics."""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter

plt.switch_backend("Agg")


COLORS = {
    "left": {"pico": "#1f77b4", "nokov": "#ff7f0e"},
    "right": {"pico": "#2ca02c", "nokov": "#d62728"},
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--metrics", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fps", type=float, default=20.0)
    parser.add_argument("--playback-speed", type=float, default=1.0)
    parser.add_argument("--trail-seconds", type=float, default=5.0)
    parser.add_argument("--dpi", type=int, default=120)
    parser.add_argument(
        "--pose-kind", choices=("tracker", "tcp", "incremental"), default="tracker"
    )
    return parser.parse_args()


def load_metrics(path: Path, pose_kind: str) -> dict[str, dict[str, np.ndarray]]:
    if pose_kind == "incremental":
        time_field = "time_from_baseline_s"
        position_error = "position_error_norm_mm"
        rotation_error = "rotation_error_angle_deg"
        pico_fields = tuple(f"pico_delta_{axis}_m" for axis in "xyz")
        nokov_fields = tuple(f"nokov_delta_{axis}_m" for axis in "xyz")
    else:
        time_field = "pico_relative_s"
        prefix = "world" if pose_kind == "tracker" else "tcp"
        position_error = (
            "world_position_error_mm" if pose_kind == "tracker" else "tcp_position_error_mm"
        )
        rotation_error = (
            "world_rotation_error_deg" if pose_kind == "tracker" else "tcp_rotation_error_deg"
        )
        pico_fields = tuple(f"pico_{prefix}_{axis}_m" for axis in "xyz")
        nokov_fields = tuple(f"nokov_{prefix}_{axis}_m" for axis in "xyz")
    fields = (
        time_field,
        position_error,
        rotation_error,
        *pico_fields,
        *nokov_fields,
    )
    rows: dict[str, list[list[float]]] = {}
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            pair = row["pair"]
            try:
                values = [float(row[field]) for field in fields]
            except (KeyError, TypeError, ValueError) as exc:
                raise RuntimeError(f"invalid metrics row for pair {pair!r}: {exc}") from exc
            if np.isfinite(values).all():
                rows.setdefault(pair, []).append(values)
    result: dict[str, dict[str, np.ndarray]] = {}
    for pair in ("left", "right"):
        values = np.asarray(rows.get(pair, []), dtype=np.float64)
        if len(values) < 2:
            raise RuntimeError(f"metrics contain fewer than two valid {pair!r} rows")
        order = np.argsort(values[:, 0], kind="stable")
        values = values[order]
        keep = np.r_[True, np.diff(values[:, 0]) > 0]
        values = values[keep]
        result[pair] = {
            "time": values[:, 0],
            "position_error": values[:, 1],
            "rotation_error": values[:, 2],
            "pico": values[:, 3:6],
            "nokov": values[:, 6:9],
        }
    return result


def interpolate_pair(values: dict[str, np.ndarray], grid: np.ndarray) -> dict[str, np.ndarray]:
    time = values["time"]

    def interpolate(array: np.ndarray) -> np.ndarray:
        if array.ndim == 1:
            return np.interp(grid, time, array)
        return np.column_stack([np.interp(grid, time, array[:, axis]) for axis in range(array.shape[1])])

    return {key: interpolate(array) for key, array in values.items() if key != "time"}


def set_equal_world_limits(axis, points: np.ndarray) -> None:
    lower = np.nanmin(points, axis=0)
    upper = np.nanmax(points, axis=0)
    padding = np.maximum((upper - lower) * 0.08, 0.01)
    lower -= padding
    upper += padding
    axis.set_xlim(lower[0], upper[0])
    axis.set_ylim(lower[1], upper[1])
    axis.set_zlim(lower[2], upper[2])
    axis.set_box_aspect(np.maximum(upper - lower, 0.01))


def main() -> int:
    args = parse_args()
    if args.fps <= 0 or args.playback_speed <= 0 or args.trail_seconds <= 0 or args.dpi <= 0:
        print("[FAIL] fps, playback speed, trail duration and dpi must be positive", file=sys.stderr)
        return 2
    if shutil.which("ffmpeg") is None:
        print("[FAIL] ffmpeg is required", file=sys.stderr)
        return 2
    metrics = args.metrics.resolve()
    output = args.output.resolve()
    if output.suffix.lower() != ".mp4":
        print("[FAIL] --output must end in .mp4", file=sys.stderr)
        return 2
    try:
        pairs = load_metrics(metrics, args.pose_kind)
    except (OSError, RuntimeError) as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 2

    begin = max(float(values["time"][0]) for values in pairs.values())
    end = min(float(values["time"][-1]) for values in pairs.values())
    source_duration = end - begin
    if source_duration <= 0:
        print("[FAIL] left/right metrics have no overlapping time range", file=sys.stderr)
        return 2
    frame_count = max(2, int(np.floor(source_duration * args.fps / args.playback_speed)) + 1)
    grid = np.linspace(begin, end, frame_count)
    animated = {pair: interpolate_pair(values, grid) for pair, values in pairs.items()}

    all_points = np.concatenate([
        values[key] for values in pairs.values() for key in ("pico", "nokov")
    ])
    figure = plt.figure(figsize=(12.8, 8.0))
    axis = figure.add_subplot(111, projection="3d")
    set_equal_world_limits(axis, all_points)
    axis_suffix = " increment" if args.pose_kind == "incremental" else ""
    axis.set_xlabel(f"NOKOV-axis X{axis_suffix} (m)")
    axis.set_ylabel(f"NOKOV-axis Y{axis_suffix} (m)")
    axis.set_zlabel(f"NOKOV-axis Z{axis_suffix} (m)")
    axis.view_init(elev=24, azim=-62)
    axis.grid(alpha=0.3)

    artists: dict[str, dict[str, object]] = {}
    for pair in ("left", "right"):
        values = pairs[pair]
        colors = COLORS[pair]
        axis.plot(
            *values["nokov"].T,
            color=colors["nokov"], linestyle="--", linewidth=1.0, alpha=0.20,
            label=f"{pair} NOKOV full path",
        )
        pico_line, = axis.plot(
            [], [], [], color=colors["pico"], linewidth=2.4, label=f"{pair} PICO trail"
        )
        nokov_line, = axis.plot(
            [], [], [], color=colors["nokov"], linestyle="--", linewidth=2.4,
            label=f"{pair} NOKOV trail",
        )
        pico_point, = axis.plot(
            [], [], [], marker="o", color=colors["pico"], markersize=7, linestyle="None"
        )
        nokov_point, = axis.plot(
            [], [], [], marker="X", color=colors["nokov"], markersize=7, linestyle="None"
        )
        error_line, = axis.plot([], [], [], color=colors["nokov"], linewidth=1.2, alpha=0.8)
        artists[pair] = {
            "pico_line": pico_line,
            "nokov_line": nokov_line,
            "pico_point": pico_point,
            "nokov_point": nokov_point,
            "error_line": error_line,
        }
    axis.legend(loc="upper left", fontsize=8, ncol=2)
    status = figure.text(
        0.69, 0.91, "", ha="left", va="top", family="monospace", fontsize=10,
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.88, "edgecolor": "0.7"},
    )
    if args.pose_kind == "tracker":
        title = "PICO Motion Tracker vs NOKOV — fixed world trajectories"
    elif args.pose_kind == "tcp":
        title = "PICO TacCap TCP vs NOKOV — fixed world trajectories"
    else:
        title = "PICO Tracker vs NOKOV — first-frame-zeroed trajectory increments"
    figure.suptitle(title, fontsize=15)
    figure.subplots_adjust(left=0.02, right=0.98, bottom=0.04, top=0.91)

    output.parent.mkdir(parents=True, exist_ok=True)
    writer = FFMpegWriter(
        fps=args.fps,
        codec="libx264",
        bitrate=3200,
        extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"],
        metadata={"title": "PICO Motion Tracker vs NOKOV"},
    )
    trail_frames = max(1, round(args.trail_seconds * args.fps / args.playback_speed))
    with writer.saving(figure, str(output), args.dpi):
        for index, timestamp in enumerate(grid):
            trail_begin = max(0, index - trail_frames + 1)
            lines = [f"time: {timestamp - begin:6.2f} / {source_duration:5.2f} s"]
            for pair in ("left", "right"):
                values = animated[pair]
                pico = values["pico"]
                nokov = values["nokov"]
                item = artists[pair]
                item["pico_line"].set_data_3d(*pico[trail_begin:index + 1].T)
                item["nokov_line"].set_data_3d(*nokov[trail_begin:index + 1].T)
                item["pico_point"].set_data_3d(*pico[index].reshape(3, 1))
                item["nokov_point"].set_data_3d(*nokov[index].reshape(3, 1))
                correspondence = np.vstack([pico[index], nokov[index]])
                item["error_line"].set_data_3d(*correspondence.T)
                lines.append(
                    f"{pair:>5}: {values['position_error'][index]:6.2f} mm  "
                    f"{values['rotation_error'][index]:5.2f} deg"
                )
            status.set_text("\n".join(lines))
            writer.grab_frame()
    plt.close(figure)

    report = {
        "schema": "pico_tracker_evaluation_video_v1",
        "metrics": str(metrics),
        "output": str(output),
        "source_duration_s": source_duration,
        "video_duration_s": source_duration / args.playback_speed,
        "fps": args.fps,
        "playback_speed": args.playback_speed,
        "trail_seconds": args.trail_seconds,
        "pose_kind": args.pose_kind,
        "frame_count": frame_count,
    }
    report_path = output.with_suffix(".json")
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
