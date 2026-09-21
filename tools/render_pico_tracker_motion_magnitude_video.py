#!/usr/bin/env python3
"""Render animated PICO/NOKOV displacement-magnitude and rotation-angle trajectories."""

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


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--metrics", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--playback-speed", type=float, default=2.0)
    parser.add_argument("--dpi", type=int, default=120)
    parser.add_argument(
        "--max-source-gap-s", type=float, default=0.05,
        help="leave video values missing instead of interpolating across a longer source gap",
    )
    return parser.parse_args()


def load_metrics(path: Path) -> dict[str, dict[str, np.ndarray]]:
    required = {
        "pair", "time_from_baseline_s", "pico_displacement_mm",
        "nokov_displacement_mm", "displacement_absolute_error_mm",
        "pico_rotation_angle_deg", "nokov_rotation_angle_deg",
        "rotation_angle_absolute_error_deg",
    }
    rows: dict[str, list[dict[str, str]]] = {}
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        missing = required.difference(reader.fieldnames or [])
        if missing:
            raise RuntimeError(f"metrics CSV is missing fields: {sorted(missing)}")
        for row in reader:
            rows.setdefault(row["pair"], []).append(row)
    if not rows:
        raise RuntimeError("metrics CSV contains no rows")
    result: dict[str, dict[str, np.ndarray]] = {}
    numeric_fields = sorted(required.difference({"pair"}))
    for pair, values in rows.items():
        data = {
            field: np.asarray([float(row[field]) for row in values], dtype=np.float64)
            for field in numeric_fields
        }
        order = np.argsort(data["time_from_baseline_s"], kind="stable")
        data = {field: array[order] for field, array in data.items()}
        keep = np.r_[True, np.diff(data["time_from_baseline_s"]) > 0]
        result[pair] = {field: array[keep] for field, array in data.items()}
    return result


def interpolate(
    data: dict[str, np.ndarray], grid: np.ndarray, max_source_gap_s: float,
) -> dict[str, np.ndarray]:
    time_s = data["time_from_baseline_s"]
    right = np.searchsorted(time_s, grid, side="left")
    left = np.clip(right - 1, 0, len(time_s) - 1)
    right = np.clip(right, 0, len(time_s) - 1)
    gap = time_s[right] - time_s[left]
    exact = np.isclose(grid, time_s[left], rtol=0.0, atol=1e-9) | np.isclose(
        grid, time_s[right], rtol=0.0, atol=1e-9
    )
    valid = exact | (gap <= max_source_gap_s)
    result = {}
    for field, values in data.items():
        if field == "time_from_baseline_s":
            continue
        interpolated = np.interp(grid, time_s, values)
        interpolated[~valid] = np.nan
        result[field] = interpolated
    return result


def padded_limit(values: list[np.ndarray], minimum_span: float = 1.0) -> tuple[float, float]:
    low = min(float(np.nanmin(value)) for value in values)
    high = max(float(np.nanmax(value)) for value in values)
    span = max(high - low, minimum_span)
    return max(0.0, low - 0.06 * span), high + 0.08 * span


def main() -> int:
    args = parse_args()
    if min(args.fps, args.playback_speed, args.dpi, args.max_source_gap_s) <= 0:
        print("[FAIL] fps, playback speed and dpi must be positive", file=sys.stderr)
        return 2
    output = args.output.resolve()
    if output.suffix.lower() != ".mp4":
        print("[FAIL] --output must end in .mp4", file=sys.stderr)
        return 2
    if shutil.which("ffmpeg") is None:
        print("[FAIL] ffmpeg is required", file=sys.stderr)
        return 2
    try:
        metrics = args.metrics.resolve()
        raw = load_metrics(metrics)
        preferred = [name for name in ("left", "right") if name in raw]
        pairs = preferred or sorted(raw)
        if len(pairs) > 2:
            pairs = pairs[:2]
        begin = max(float(raw[pair]["time_from_baseline_s"][0]) for pair in pairs)
        end = min(float(raw[pair]["time_from_baseline_s"][-1]) for pair in pairs)
        if end <= begin:
            raise RuntimeError("pair timelines do not overlap")
        source_duration = end - begin
        frame_count = max(2, round(source_duration / args.playback_speed * args.fps))
        grid = np.linspace(begin, end, frame_count)
        animated = {
            pair: interpolate(raw[pair], grid, args.max_source_gap_s) for pair in pairs
        }
    except (OSError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] cannot prepare magnitude video: {exc}", file=sys.stderr)
        return 2

    plt.switch_backend("Agg")
    figure, axes = plt.subplots(2, len(pairs), figsize=(7.3 * len(pairs), 8.5), squeeze=False)
    artists: dict[str, dict[str, object]] = {}
    for column, pair in enumerate(pairs):
        values = animated[pair]
        distance_axis = axes[0, column]
        rotation_axis = axes[1, column]
        distance_axis.set_title(f"{pair}: displacement magnitude from initial frame")
        distance_axis.set_ylabel("distance (mm)")
        rotation_axis.set_title(f"{pair}: rotation magnitude from initial frame")
        rotation_axis.set_ylabel("angle (deg)")
        rotation_axis.set_xlabel("time from baseline (s)")
        for axis in (distance_axis, rotation_axis):
            axis.set_xlim(begin, end)
            axis.grid(alpha=0.3)
        distance_axis.set_ylim(*padded_limit([
            values["pico_displacement_mm"], values["nokov_displacement_mm"]
        ]))
        rotation_axis.set_ylim(*padded_limit([
            values["pico_rotation_angle_deg"], values["nokov_rotation_angle_deg"]
        ]))
        pico_distance, = distance_axis.plot([], [], color="#1f77b4", linewidth=2.1, label="PICO")
        nokov_distance, = distance_axis.plot([], [], color="#ff7f0e", linewidth=2.1, linestyle="--", label="NOKOV")
        pico_distance_point, = distance_axis.plot([], [], "o", color="#1f77b4", markersize=6)
        nokov_distance_point, = distance_axis.plot([], [], "X", color="#ff7f0e", markersize=6)
        distance_error, = distance_axis.plot([], [], color="0.2", linewidth=1.2, alpha=0.8)
        pico_rotation, = rotation_axis.plot([], [], color="#1f77b4", linewidth=2.1, label="PICO")
        nokov_rotation, = rotation_axis.plot([], [], color="#ff7f0e", linewidth=2.1, linestyle="--", label="NOKOV")
        pico_rotation_point, = rotation_axis.plot([], [], "o", color="#1f77b4", markersize=6)
        nokov_rotation_point, = rotation_axis.plot([], [], "X", color="#ff7f0e", markersize=6)
        rotation_error, = rotation_axis.plot([], [], color="0.2", linewidth=1.2, alpha=0.8)
        distance_axis.legend(loc="upper left")
        rotation_axis.legend(loc="upper left")
        artists[pair] = {
            "pico_distance": pico_distance,
            "nokov_distance": nokov_distance,
            "pico_distance_point": pico_distance_point,
            "nokov_distance_point": nokov_distance_point,
            "distance_error": distance_error,
            "pico_rotation": pico_rotation,
            "nokov_rotation": nokov_rotation,
            "pico_rotation_point": pico_rotation_point,
            "nokov_rotation_point": nokov_rotation_point,
            "rotation_error": rotation_error,
        }
    status = figure.text(
        0.5, 0.925, "", ha="center", va="top", family="monospace", fontsize=10,
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.9, "edgecolor": "0.7"},
    )
    figure.suptitle(
        "PICO Tracker vs NOKOV — coordinate-free local motion magnitudes",
        fontsize=15, y=0.985,
    )
    figure.subplots_adjust(left=0.07, right=0.98, bottom=0.07, top=0.79, wspace=0.16, hspace=0.31)

    output.parent.mkdir(parents=True, exist_ok=True)
    writer = FFMpegWriter(
        fps=args.fps, codec="libx264", bitrate=3200,
        extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"],
        metadata={"title": "PICO/NOKOV local motion magnitudes"},
    )
    with writer.saving(figure, str(output), args.dpi):
        for index, timestamp in enumerate(grid):
            lines = [f"time: {timestamp - begin:6.2f} / {source_duration:5.2f} s"]
            x = grid[:index + 1]
            for pair in pairs:
                values = animated[pair]
                item = artists[pair]
                pd = values["pico_displacement_mm"]
                nd = values["nokov_displacement_mm"]
                pr = values["pico_rotation_angle_deg"]
                nr = values["nokov_rotation_angle_deg"]
                item["pico_distance"].set_data(x, pd[:index + 1])
                item["nokov_distance"].set_data(x, nd[:index + 1])
                item["pico_distance_point"].set_data([timestamp], [pd[index]])
                item["nokov_distance_point"].set_data([timestamp], [nd[index]])
                item["distance_error"].set_data([timestamp, timestamp], [pd[index], nd[index]])
                item["pico_rotation"].set_data(x, pr[:index + 1])
                item["nokov_rotation"].set_data(x, nr[:index + 1])
                item["pico_rotation_point"].set_data([timestamp], [pr[index]])
                item["nokov_rotation_point"].set_data([timestamp], [nr[index]])
                item["rotation_error"].set_data([timestamp, timestamp], [pr[index], nr[index]])
                if np.isfinite([pd[index], nd[index], pr[index], nr[index]]).all():
                    lines.append(
                        f"{pair:>5}: |distance error|={abs(pd[index] - nd[index]):6.2f} mm  "
                        f"|angle error|={abs(pr[index] - nr[index]):5.2f} deg"
                    )
                else:
                    lines.append(f"{pair:>5}: missing NOKOV truth — long gap not filled")
            status.set_text("\n".join(lines))
            writer.grab_frame()
    plt.close(figure)

    report = {
        "schema": "pico_tracker_motion_magnitude_video_v1",
        "metrics": str(metrics),
        "output": str(output),
        "source_duration_s": source_duration,
        "video_duration_s": source_duration / args.playback_speed,
        "fps": args.fps,
        "playback_speed": args.playback_speed,
        "frame_count": frame_count,
        "max_source_gap_s": args.max_source_gap_s,
        "pairs": pairs,
        "important": "Scalar magnitude animation; no common XYZ trajectory or Q mapping is used.",
    }
    output.with_suffix(".json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
