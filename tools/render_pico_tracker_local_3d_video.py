#!/usr/bin/env python3
"""Render PICO/NOKOV trajectories in four independent initial-local 3D frames."""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter
from matplotlib.lines import Line2D
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import build_aligned_pair


AXIS_COLORS = ("#d62728", "#2ca02c", "#1f77b4")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--sync-json", type=Path)
    parser.add_argument(
        "--pair", action="append", required=True,
        help="repeat NAME,PICO_SERIAL,NOKOV_RIGID for left and right Tracker",
    )
    parser.add_argument("--nokov-head-rigid-body", default="pico_hmd")
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--playback-speed", type=float, default=2.0)
    parser.add_argument("--trail-seconds", type=float, default=5.0)
    parser.add_argument("--pose-axis-length-mm", type=float, default=25.0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--allow-needs-review-sync", action="store_true")
    parser.add_argument("--dpi", type=int, default=120)
    return parser.parse_args()


def parse_pairs(values: list[str]) -> list[dict[str, str]]:
    result = []
    names: set[str] = set()
    for value in values:
        fields = [field.strip() for field in value.split(",")]
        if len(fields) != 3 or not all(fields):
            raise ValueError(f"invalid --pair {value!r}; expected NAME,PICO_SERIAL,NOKOV_RIGID")
        name, serial, rigid = fields
        if name in names:
            raise ValueError(f"duplicate pair name {name!r}")
        names.add(name)
        result.append({"name": name, "serial": serial, "rigid": rigid})
    return result


def local_pose(poses: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    position = poses[:, :3, 3]
    rotation = poses[:, :3, :3]
    local_position = (position - position[0]) @ rotation[0]
    local_rotation = rotation[0].T[None] @ rotation
    distance_mm = np.linalg.norm(local_position, axis=1) * 1000.0
    angle_deg = np.degrees(Rotation.from_matrix(local_rotation).magnitude())
    return local_position * 1000.0, local_rotation, distance_mm, angle_deg


def nearest_indexes(time_s: np.ndarray, grid: np.ndarray) -> np.ndarray:
    right = np.searchsorted(time_s, grid, side="left")
    right = np.clip(right, 0, len(time_s) - 1)
    left = np.maximum(right - 1, 0)
    choose_left = np.abs(time_s[left] - grid) <= np.abs(time_s[right] - grid)
    return np.where(choose_left, left, right)


def set_equal_limits(axis: Any, points: np.ndarray, extra_mm: float) -> None:
    low = np.min(points, axis=0)
    high = np.max(points, axis=0)
    center = 0.5 * (low + high)
    half = 0.56 * max(float(np.max(high - low)), 2.0 * extra_mm, 20.0)
    axis.set_xlim(center[0] - half, center[0] + half)
    axis.set_ylim(center[1] - half, center[1] + half)
    axis.set_zlim(center[2] - half, center[2] + half)
    axis.set_box_aspect((1.0, 1.0, 1.0))


def main() -> int:
    args = parse_args()
    if min(
        args.fps, args.playback_speed, args.trail_seconds, args.pose_axis_length_mm,
        args.max_interpolation_gap_s, args.dpi,
    ) <= 0:
        print("[FAIL] fps, speed, trail, lengths, gaps and dpi must be positive", file=sys.stderr)
        return 2
    output = args.output.resolve()
    if output.suffix.lower() != ".mp4":
        print("[FAIL] --output must end in .mp4", file=sys.stderr)
        return 2
    if shutil.which("ffmpeg") is None:
        print("[FAIL] ffmpeg is required", file=sys.stderr)
        return 2
    try:
        pairs = parse_pairs(args.pair)
        if len(pairs) != 2:
            raise ValueError("this four-panel renderer requires exactly two --pair values")
        session = args.session_dir.resolve()
        sync_path = (
            args.sync_json or session / "synchronization" / "pico_nokov_sync.json"
        ).resolve()
        sync = json.loads(sync_path.read_text(encoding="utf-8-sig"))
        sync_status = str(sync.get("status", "unknown"))
        if sync_status != "ok" and not args.allow_needs_review_sync:
            raise RuntimeError(
                "synchronization status is not ok; use --allow-needs-review-sync for diagnostics"
            )
        datasets: dict[str, dict[str, Any]] = {}
        for pair in pairs:
            data = build_aligned_pair(
                session, sync, pair["serial"], args.nokov_head_rigid_body,
                pair["rigid"], args.max_interpolation_gap_s,
                nokov_pose_csv=args.nokov_rigid_body_csv,
            )
            pico = local_pose(data.pico_tracker)
            nokov = local_pose(data.nokov_tracker_rigid)
            relative_time = data.pico_relative_s - data.pico_relative_s[0]
            datasets[pair["name"]] = {
                "time": relative_time,
                "pico_position": pico[0], "pico_rotation": pico[1],
                "pico_distance": pico[2], "pico_angle": pico[3],
                "nokov_position": nokov[0], "nokov_rotation": nokov[1],
                "nokov_distance": nokov[2], "nokov_angle": nokov[3],
            }
        duration = min(float(value["time"][-1]) for value in datasets.values())
        frame_count = max(2, round(duration / args.playback_speed * args.fps))
        grid = np.linspace(0.0, duration, frame_count)
        for values in datasets.values():
            values["video_indexes"] = nearest_indexes(values["time"], grid)
            values["video_available"] = (
                np.abs(values["time"][values["video_indexes"]] - grid)
                <= 0.5 * args.max_interpolation_gap_s
            )
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] cannot prepare local 3D video: {exc}", file=sys.stderr)
        return 2

    plt.switch_backend("Agg")
    figure = plt.figure(figsize=(14.5, 10.2))
    axes: dict[tuple[str, str], Any] = {}
    artists: dict[tuple[str, str], dict[str, Any]] = {}
    system_style = {"pico": ("PICO Tracker", "#1f77b4"), "nokov": ("NOKOV rigid", "#ff7f0e")}
    for row, pair in enumerate(pairs):
        name = pair["name"]
        values = datasets[name]
        combined = np.vstack([values["pico_position"], values["nokov_position"], np.zeros((1, 3))])
        for column, system in enumerate(("pico", "nokov")):
            label, color = system_style[system]
            axis = figure.add_subplot(2, 2, row * 2 + column + 1, projection="3d")
            axis.set_title(f"{name} — {label} own initial-local frame")
            axis.set_xlabel("local X (mm)")
            axis.set_ylabel("local Y (mm)")
            axis.set_zlabel("local Z (mm)")
            axis.grid(alpha=0.3)
            axis.view_init(elev=24, azim=-58)
            set_equal_limits(axis, combined, args.pose_axis_length_mm)
            axis.scatter(0.0, 0.0, 0.0, marker="D", color="black", s=32)
            trajectory, = axis.plot([], [], [], color=color, linewidth=2.0)
            point, = axis.plot([], [], [], marker="o", color=color, markersize=7, linestyle="None")
            radial, = axis.plot([], [], [], color="0.35", linewidth=1.2, linestyle=":")
            frame_axes = [
                axis.plot([], [], [], color=axis_color, linewidth=2.4)[0]
                for axis_color in AXIS_COLORS
            ]
            axes[(name, system)] = axis
            artists[(name, system)] = {
                "trajectory": trajectory, "point": point, "radial": radial,
                "frame_axes": frame_axes,
            }

    legend = [
        Line2D([0], [0], color="#1f77b4", linewidth=2.2, label="PICO local trajectory"),
        Line2D([0], [0], color="#ff7f0e", linewidth=2.2, label="NOKOV local trajectory"),
        *[
            Line2D([0], [0], color=color, linewidth=2.4, label=f"current local {name} axis")
            for name, color in zip("XYZ", AXIS_COLORS, strict=True)
        ],
    ]
    figure.legend(handles=legend, loc="lower center", ncol=5, fontsize=9)
    status = figure.text(
        0.5, 0.925, "", ha="center", va="top", family="monospace", fontsize=10,
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.9, "edgecolor": "0.7"},
    )
    figure.suptitle(
        "PICO Tracker vs NOKOV — independent initial-local 3D trajectories",
        fontsize=15, y=0.985,
    )
    figure.subplots_adjust(left=0.02, right=0.98, bottom=0.08, top=0.83, wspace=0.02, hspace=0.18)

    output.parent.mkdir(parents=True, exist_ok=True)
    writer = FFMpegWriter(
        fps=args.fps, codec="libx264", bitrate=3600,
        extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"],
        metadata={"title": "PICO/NOKOV independent initial-local 3D trajectories"},
    )
    trail_frames = max(1, round(args.trail_seconds * args.fps / args.playback_speed))
    with writer.saving(figure, str(output), args.dpi):
        for video_index, timestamp in enumerate(grid):
            lines = [f"time: {timestamp:6.2f} / {duration:5.2f} s"]
            for pair in pairs:
                name = pair["name"]
                values = datasets[name]
                sample_index = int(values["video_indexes"][video_index])
                available = bool(values["video_available"][video_index])
                begin_video = max(0, video_index - trail_frames + 1)
                begin_sample = int(values["video_indexes"][begin_video])
                for system in ("pico", "nokov"):
                    position = values[f"{system}_position"]
                    rotation = values[f"{system}_rotation"]
                    item = artists[(name, system)]
                    trail = position[begin_sample:sample_index + 1].copy()
                    trail_time = values["time"][begin_sample:sample_index + 1]
                    if len(trail) > 1:
                        trail[1:][np.diff(trail_time) > args.max_interpolation_gap_s] = np.nan
                    current = position[sample_index]
                    item["trajectory"].set_data_3d(*trail.T)
                    shown = current.reshape(3, 1) if available else np.empty((3, 0))
                    item["point"].set_data_3d(*shown)
                    item["radial"].set_data_3d(*(
                        np.vstack([np.zeros(3), current]).T if available else np.empty((3, 0))
                    ))
                    for axis_index, line in enumerate(item["frame_axes"]):
                        endpoint = current + rotation[sample_index, :, axis_index] * args.pose_axis_length_mm
                        line.set_data_3d(*(
                            np.vstack([current, endpoint]).T if available else np.empty((3, 0))
                        ))
                pd = values["pico_distance"][sample_index]
                nd = values["nokov_distance"][sample_index]
                pa = values["pico_angle"][sample_index]
                na = values["nokov_angle"][sample_index]
                if available:
                    lines.append(
                        f"{name:>5}: |distance magnitude error|={abs(pd - nd):6.2f} mm  "
                        f"|rotation magnitude error|={abs(pa - na):5.2f} deg"
                    )
                else:
                    lines.append(f"{name:>5}: missing NOKOV truth — long gap not filled")
            status.set_text("\n".join(lines))
            writer.grab_frame()
    plt.close(figure)

    report = {
        "schema": "pico_tracker_nokov_initial_local_3d_video_v1",
        "session_dir": str(session),
        "sync_json": str(sync_path),
        "sync_status": sync_status,
        "nokov_rigid_body_csv": (
            str(args.nokov_rigid_body_csv.resolve())
            if args.nokov_rigid_body_csv else
            str(session / "nokov" / "nokov_rigid_bodies.csv")
        ),
        "output": str(output),
        "source_duration_s": duration,
        "video_duration_s": duration / args.playback_speed,
        "fps": args.fps,
        "playback_speed": args.playback_speed,
        "trail_seconds": args.trail_seconds,
        "frame_count": frame_count,
        "long_gaps_hidden": True,
        "important": (
            "Four independent initial-local 3D spaces. The panels are not a common XYZ "
            "frame and are not overlaid using Q or a mount extrinsic."
        ),
    }
    output.with_suffix(".json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
