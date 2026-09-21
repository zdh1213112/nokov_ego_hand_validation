#!/usr/bin/env python3
"""Visualize pairwise NOKOV-rigid/PICO-device mount extrinsic frames."""

from __future__ import annotations

import argparse
import csv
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

AXIS_COLORS = ("#d62728", "#2ca02c", "#1f77b4")
AXIS_NAMES = ("X", "Y", "Z")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration-json", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="static PNG output")
    parser.add_argument("--video", type=Path, help="optional rotating MP4 output")
    parser.add_argument("--axis-length-mm", type=float, default=35.0)
    parser.add_argument("--dpi", type=int, default=160)
    parser.add_argument("--video-fps", type=float, default=20.0)
    parser.add_argument("--video-duration-s", type=float, default=10.0)
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--session-dir", type=Path,
        help=(
            "draw one real NOKOV-world snapshot from "
            "SESSION_DIR/nokov/nokov_rigid_bodies.csv"
        ),
    )
    source.add_argument(
        "--nokov-rigid-csv", type=Path,
        help="draw one real NOKOV-world snapshot from this rigid-body CSV",
    )
    parser.add_argument(
        "--nokov-frame-index", type=int, default=0,
        help="zero-based common NOKOV frame index for world snapshot mode; negative indexes allowed",
    )
    return parser.parse_args()


def transform_matrix(record: dict[str, Any]) -> np.ndarray:
    matrix = np.asarray(record["matrix"], dtype=np.float64)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise RuntimeError("extrinsic matrix must be a finite 4x4 matrix")
    if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8):
        raise RuntimeError("extrinsic matrix has an invalid homogeneous last row")
    return matrix


def load_pairs(path: Path) -> list[dict[str, Any]]:
    calibration = json.loads(path.read_text(encoding="utf-8-sig"))
    if calibration.get("schema") != "pico_nokov_joint_mount_extrinsics_v1":
        raise RuntimeError("unsupported calibration JSON schema")
    pairs = calibration.get("pairs", {})
    required = ("left", "right")
    if any(name not in pairs for name in required):
        raise RuntimeError("calibration must contain left and right Tracker pairs")
    return [
        {
            "title": "HMD mount extrinsic",
            "transform_name": "T_BH_H",
            "rigid_label": "B_H  NOKOV HMD rigid",
            "rigid_body_name": calibration["nokov_head_rigid_body"],
            "device_label": "H  PICO HMD",
            "matrix": transform_matrix(calibration["T_BH_H"]),
        },
        {
            "title": "Left Tracker mount extrinsic",
            "transform_name": "T_BL_TL",
            "rigid_label": "B_L  NOKOV left rigid",
            "rigid_body_name": pairs["left"]["nokov_tracker_rigid_body"],
            "device_label": "T_L  PICO left Tracker",
            "matrix": transform_matrix(pairs["left"]["T_Bs_Ts"]),
        },
        {
            "title": "Right Tracker mount extrinsic",
            "transform_name": "T_BR_TR",
            "rigid_label": "B_R  NOKOV right rigid",
            "rigid_body_name": pairs["right"]["nokov_tracker_rigid_body"],
            "device_label": "T_R  PICO right Tracker",
            "matrix": transform_matrix(pairs["right"]["T_Bs_Ts"]),
        },
    ]


def load_world_snapshot(
    path: Path, pairs: list[dict[str, Any]], frame_index: int
) -> tuple[str, dict[str, np.ndarray], int]:
    required_names = {pair["rigid_body_name"] for pair in pairs}
    frames: dict[str, dict[str, np.ndarray]] = {}
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        fieldnames = set(reader.fieldnames or [])
        frame_field = "frame_no" if "frame_no" in fieldnames else "device_timestamp_raw"
        required_fields = {
            frame_field, "rigid_body_name", "valid_numeric", "x_mm", "y_mm", "z_mm",
            "qx", "qy", "qz", "qw",
        }
        missing = required_fields.difference(fieldnames)
        if missing:
            raise RuntimeError(f"NOKOV CSV is missing fields: {sorted(missing)}")
        for row in reader:
            name = row["rigid_body_name"]
            if name not in required_names or row.get("valid_numeric", "1") != "1":
                continue
            try:
                key = row[frame_field]
                position_m = 0.001 * np.asarray(
                    [float(row[field]) for field in ("x_mm", "y_mm", "z_mm")],
                    dtype=np.float64,
                )
                quaternion = np.asarray(
                    [float(row[field]) for field in ("qx", "qy", "qz", "qw")],
                    dtype=np.float64,
                )
                quaternion /= np.linalg.norm(quaternion)
                matrix = np.eye(4, dtype=np.float64)
                matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
                matrix[:3, 3] = position_m
            except (TypeError, ValueError, ZeroDivisionError):
                continue
            if np.isfinite(matrix).all():
                frames.setdefault(key, {})[name] = matrix
    common = [(key, values) for key, values in frames.items() if required_names <= values.keys()]
    if not common:
        raise RuntimeError(
            f"no NOKOV frame contains all required rigid bodies {sorted(required_names)}"
        )
    index = frame_index if frame_index >= 0 else len(common) + frame_index
    if not 0 <= index < len(common):
        raise RuntimeError(
            f"--nokov-frame-index {frame_index} is outside {len(common)} common frames"
        )
    key, snapshot = common[index]
    return f"{frame_field}={key}", snapshot, len(common)


def draw_frame(
    axis,
    matrix: np.ndarray,
    label: str,
    axis_length_mm: float,
    linestyle: str,
    linewidth: float,
    origin_marker: str,
) -> np.ndarray:
    origin = matrix[:3, 3] * 1000.0
    rotation = matrix[:3, :3]
    endpoints = []
    axis.scatter(*origin, color="black", marker=origin_marker, s=38, depthshade=False)
    axis.text(*(origin + np.array([2.0, 2.0, 2.0])), label, fontsize=8, color="black")
    for index, (name, color) in enumerate(zip(AXIS_NAMES, AXIS_COLORS, strict=True)):
        endpoint = origin + rotation[:, index] * axis_length_mm
        endpoints.append(endpoint)
        axis.plot(
            *np.vstack([origin, endpoint]).T,
            color=color,
            linestyle=linestyle,
            linewidth=linewidth,
        )
        axis.scatter(*endpoint, color=color, marker="^", s=24, depthshade=False)
        axis.text(*endpoint, name, color=color, fontsize=8, fontweight="bold")
    return np.vstack([origin, endpoints])


def configure_figure(
    pairs: list[dict[str, Any]], axis_length_mm: float
) -> tuple[plt.Figure, list[Any]]:
    figure = plt.figure(figsize=(16.5, 6.1))
    axes = [figure.add_subplot(1, 3, index + 1, projection="3d") for index in range(3)]
    bounds: list[np.ndarray] = []
    for axis, pair in zip(axes, pairs, strict=True):
        identity = np.eye(4, dtype=np.float64)
        rigid_points = draw_frame(
            axis, identity, pair["rigid_label"], axis_length_mm, "-", 3.0, "o"
        )
        device_points = draw_frame(
            axis, pair["matrix"], pair["device_label"], axis_length_mm, "--", 2.4, "s"
        )
        rigid_origin = np.zeros(3, dtype=np.float64)
        device_origin = pair["matrix"][:3, 3] * 1000.0
        axis.plot(
            *np.vstack([rigid_origin, device_origin]).T,
            color="0.25", linestyle=":", linewidth=1.7,
        )
        translation_norm = float(np.linalg.norm(device_origin))
        rotation_deg = float(np.degrees(Rotation.from_matrix(pair["matrix"][:3, :3]).magnitude()))
        translation = ", ".join(f"{value:+.1f}" for value in device_origin)
        axis.set_title(
            f"{pair['title']}\n{pair['transform_name']}: t=[{translation}] mm, "
            f"|t|={translation_norm:.1f} mm, angle={rotation_deg:.1f}°",
            fontsize=10,
        )
        axis.set_xlabel("rigid X (mm)")
        axis.set_ylabel("rigid Y (mm)")
        axis.set_zlabel("rigid Z (mm)")
        axis.grid(alpha=0.3)
        axis.view_init(elev=24, azim=-58)
        bounds.append(np.vstack([rigid_points, device_points]))

    largest_span = 0.0
    for points in bounds:
        extent = np.ptp(points, axis=0)
        largest_span = max(largest_span, float(np.max(extent)))
    half_span = 0.58 * max(largest_span, 2.0 * axis_length_mm)
    for axis, points in zip(axes, bounds, strict=True):
        center = 0.5 * (np.min(points, axis=0) + np.max(points, axis=0))
        axis.set_xlim(center[0] - half_span, center[0] + half_span)
        axis.set_ylim(center[1] - half_span, center[1] + half_span)
        axis.set_zlim(center[2] - half_span, center[2] + half_span)
        axis.set_box_aspect((1.0, 1.0, 1.0))

    legend = [
        Line2D([0], [0], color="black", linewidth=3, linestyle="-", label="NOKOV rigid frame"),
        Line2D([0], [0], color="black", linewidth=2.4, linestyle="--", label="PICO device frame"),
        Line2D([0], [0], color="0.25", linewidth=1.7, linestyle=":", label="origin offset"),
        *[
            Line2D([0], [0], color=color, linewidth=3, label=f"{name} axis")
            for name, color in zip(AXIS_NAMES, AXIS_COLORS, strict=True)
        ],
    ]
    figure.legend(handles=legend, loc="lower center", ncol=6, fontsize=9)
    figure.suptitle(
        "Pairwise mount extrinsics: NOKOV rigid frames and PICO device frames\n"
        "Convention: T_A_B maps coordinates from frame B into frame A",
        fontsize=14,
    )
    figure.subplots_adjust(left=0.02, right=0.98, bottom=0.13, top=0.83, wspace=0.08)
    return figure, axes


def configure_world_figure(
    pairs: list[dict[str, Any]], snapshot: dict[str, np.ndarray],
    frame_label: str, axis_length_mm: float,
) -> tuple[plt.Figure, list[Any]]:
    figure = plt.figure(figsize=(12.5, 9.0))
    axis = figure.add_subplot(111, projection="3d")
    points = [draw_frame(
        axis, np.eye(4, dtype=np.float64), "N  NOKOV world",
        axis_length_mm * 1.5, "-", 3.6, "D",
    )]
    for pair in pairs:
        rigid = snapshot[pair["rigid_body_name"]]
        device = rigid @ pair["matrix"]
        rigid_points = draw_frame(
            axis, rigid, pair["rigid_label"], axis_length_mm, "-", 2.8, "o",
        )
        device_points = draw_frame(
            axis, device, pair["device_label"] + " (from extrinsic)",
            axis_length_mm, "--", 2.1, "s",
        )
        axis.plot(
            *np.vstack([rigid[:3, 3], device[:3, 3]]).T * 1000.0,
            color="0.25", linestyle=":", linewidth=1.5,
        )
        points.extend([rigid_points, device_points])

    all_points = np.vstack(points)
    center = 0.5 * (np.min(all_points, axis=0) + np.max(all_points, axis=0))
    half_span = 0.56 * max(float(np.max(np.ptp(all_points, axis=0))), 3.0 * axis_length_mm)
    axis.set_xlim(center[0] - half_span, center[0] + half_span)
    axis.set_ylim(center[1] - half_span, center[1] + half_span)
    axis.set_zlim(center[2] - half_span, center[2] + half_span)
    axis.set_box_aspect((1.0, 1.0, 1.0))
    axis.set_xlabel("NOKOV world X (mm)")
    axis.set_ylabel("NOKOV world Y (mm)")
    axis.set_zlabel("NOKOV world Z (mm)")
    axis.grid(alpha=0.3)
    axis.view_init(elev=24, azim=-58)
    legend = [
        Line2D([0], [0], color="black", linewidth=2.8, linestyle="-", label="actual NOKOV rigid frame"),
        Line2D([0], [0], color="black", linewidth=2.1, linestyle="--", label="device frame from mount extrinsic"),
        Line2D([0], [0], color="0.25", linewidth=1.5, linestyle=":", label="origin offset"),
        *[
            Line2D([0], [0], color=color, linewidth=3, label=f"{name} axis")
            for name, color in zip(AXIS_NAMES, AXIS_COLORS, strict=True)
        ],
    ]
    figure.legend(handles=legend, loc="lower center", ncol=3, fontsize=9)
    figure.suptitle(
        "Real NOKOV-world rigid-body coordinate frames\n"
        f"{frame_label}; solid axes use recorded NOKOV quaternions",
        fontsize=14,
    )
    figure.subplots_adjust(left=0.04, right=0.96, bottom=0.13, top=0.88)
    return figure, [axis]


def main() -> int:
    args = parse_args()
    if min(
        args.axis_length_mm, args.dpi, args.video_fps, args.video_duration_s
    ) <= 0:
        print("[FAIL] lengths, dpi, video fps and duration must be positive", file=sys.stderr)
        return 2
    calibration_path = args.calibration_json.resolve()
    output = args.output.resolve()
    if output.suffix.lower() != ".png":
        print("[FAIL] --output must end in .png", file=sys.stderr)
        return 2
    try:
        pairs = load_pairs(calibration_path)
        csv_path = None
        if args.session_dir is not None:
            csv_path = args.session_dir.resolve() / "nokov" / "nokov_rigid_bodies.csv"
        elif args.nokov_rigid_csv is not None:
            csv_path = args.nokov_rigid_csv.resolve()
        snapshot_info = (
            load_world_snapshot(csv_path, pairs, args.nokov_frame_index)
            if csv_path is not None else None
        )
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 2

    plt.switch_backend("Agg")
    if snapshot_info is None:
        figure, axes = configure_figure(pairs, args.axis_length_mm)
    else:
        frame_label, snapshot, _common_count = snapshot_info
        figure, axes = configure_world_figure(
            pairs, snapshot, frame_label, args.axis_length_mm
        )
    output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output, dpi=args.dpi)

    video_path = args.video.resolve() if args.video else None
    if video_path is not None:
        if video_path.suffix.lower() != ".mp4":
            print("[FAIL] --video must end in .mp4", file=sys.stderr)
            return 2
        if shutil.which("ffmpeg") is None:
            print("[FAIL] ffmpeg is required for --video", file=sys.stderr)
            return 2
        video_path.parent.mkdir(parents=True, exist_ok=True)
        frame_count = max(2, round(args.video_duration_s * args.video_fps))
        writer = FFMpegWriter(
            fps=args.video_fps,
            codec="libx264",
            bitrate=3000,
            extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"],
            metadata={"title": "PICO/NOKOV pairwise mount extrinsics"},
        )
        with writer.saving(figure, str(video_path), args.dpi):
            for index in range(frame_count):
                azimuth = -58.0 + 360.0 * index / frame_count
                for axis in axes:
                    axis.view_init(elev=24, azim=azimuth)
                writer.grab_frame()
    plt.close(figure)

    report = {
        "schema": "pico_nokov_extrinsic_visualization_v1",
        "calibration_json": str(calibration_path),
        "output": str(output),
        "video": str(video_path) if video_path else None,
        "axis_length_mm": args.axis_length_mm,
        "mode": "nokov_world_snapshot" if snapshot_info is not None else "pairwise_local",
        "nokov_rigid_csv": str(csv_path) if csv_path is not None else None,
        "nokov_frame": (
            {
                "selected": snapshot_info[0],
                "index": args.nokov_frame_index,
                "common_frame_count": snapshot_info[2],
            }
            if snapshot_info is not None else None
        ),
        "pairs": [
            {
                "transform": pair["transform_name"],
                "translation_mm": (pair["matrix"][:3, 3] * 1000.0).tolist(),
                "translation_norm_mm": float(np.linalg.norm(pair["matrix"][:3, 3]) * 1000.0),
                "rotation_angle_deg": float(
                    np.degrees(Rotation.from_matrix(pair["matrix"][:3, :3]).magnitude())
                ),
            }
            for pair in pairs
        ],
    }
    report_path = output.with_suffix(".json")
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
