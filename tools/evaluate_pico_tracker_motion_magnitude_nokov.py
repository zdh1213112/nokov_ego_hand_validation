#!/usr/bin/env python3
"""Compare coordinate-free PICO/NOKOV motion magnitudes in each initial local frame."""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import build_aligned_pair, metric_summary, relative_transforms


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
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument(
        "--window-s", action="append", type=float,
        help="RPE window in seconds; repeat as needed (default: 0.1, 1, 5)",
    )
    parser.add_argument("--allow-needs-review-sync", action="store_true")
    parser.add_argument(
        "--motion-reference", choices=("tracker-world", "head-relative"),
        default="tracker-world",
        help=(
            "tracker-world compares each Tracker/rigid world trajectory; head-relative "
            "first forms inverse(T_world_head)*T_world_tracker in each system"
        ),
    )
    parser.add_argument("--no-plot", action="store_true")
    return parser.parse_args()


def parse_pairs(values: list[str]) -> list[dict[str, str]]:
    result: list[dict[str, str]] = []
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


def pose_magnitudes(
    positions: np.ndarray, rotations: np.ndarray, baseline: int = 0,
) -> tuple[np.ndarray, np.ndarray]:
    # R0.T expresses the displacement in the initial local axes. Its Euclidean norm
    # equals the world-expressed displacement norm, so no world-axis mapping is needed.
    local_translation = (positions - positions[baseline]) @ rotations[baseline]
    relative_rotation = rotations[baseline].T[None] @ rotations
    return (
        np.linalg.norm(local_translation, axis=1),
        Rotation.from_matrix(relative_rotation).magnitude(),
    )


def window_magnitudes(
    time_s: np.ndarray, positions: np.ndarray, rotations: np.ndarray, window_s: float,
) -> dict[str, np.ndarray]:
    end = np.searchsorted(time_s, time_s + window_s, side="left")
    valid = end < len(time_s)
    begin = np.flatnonzero(valid)
    end = end[valid]
    actual_window = time_s[end] - time_s[begin]
    translation = np.linalg.norm(positions[end] - positions[begin], axis=1)
    relative_rotation = np.swapaxes(rotations[begin], 1, 2) @ rotations[end]
    angle = Rotation.from_matrix(relative_rotation).magnitude()
    return {
        "begin": begin,
        "end": end,
        "actual_window_s": actual_window,
        "translation": translation,
        "rotation": angle,
    }


def signed_summary(values: np.ndarray, scale: float) -> dict[str, float]:
    scaled = np.asarray(values, dtype=np.float64) * scale
    return {
        "count": int(len(scaled)),
        "mean_signed": float(np.mean(scaled)),
        "median_signed": float(np.median(scaled)),
        "std": float(np.std(scaled)),
    }


def evaluate_pair(data: Any, windows_s: list[float]) -> dict[str, Any]:
    pico_position = data.pico_tracker[:, :3, 3]
    pico_rotation = data.pico_tracker[:, :3, :3]
    nokov_position = data.nokov_tracker_rigid[:, :3, 3]
    nokov_rotation = data.nokov_tracker_rigid[:, :3, :3]
    pico_distance, pico_angle = pose_magnitudes(pico_position, pico_rotation)
    nokov_distance, nokov_angle = pose_magnitudes(nokov_position, nokov_rotation)
    distance_signed = pico_distance - nokov_distance
    angle_signed = pico_angle - nokov_angle

    windows: dict[str, dict[str, Any]] = {}
    for window_s in windows_s:
        pico = window_magnitudes(data.pico_relative_s, pico_position, pico_rotation, window_s)
        nokov = window_magnitudes(data.pico_relative_s, nokov_position, nokov_rotation, window_s)
        # Both are sampled on the same synchronized PICO timeline, so window indexes match.
        if not np.array_equal(pico["begin"], nokov["begin"]):
            raise RuntimeError("internal window index mismatch")
        distance_difference = pico["translation"] - nokov["translation"]
        angle_difference = pico["rotation"] - nokov["rotation"]
        windows[f"{window_s:g}"] = {
            "window_s": window_s,
            "begin": pico["begin"],
            "end": pico["end"],
            "actual_window_s": pico["actual_window_s"],
            "pico_distance": pico["translation"],
            "nokov_distance": nokov["translation"],
            "distance_signed_error": distance_difference,
            "distance_absolute_error": np.abs(distance_difference),
            "pico_angle": pico["rotation"],
            "nokov_angle": nokov["rotation"],
            "angle_signed_error": angle_difference,
            "angle_absolute_error": np.abs(angle_difference),
        }
    return {
        "data": data,
        "pico_distance": pico_distance,
        "nokov_distance": nokov_distance,
        "distance_signed_error": distance_signed,
        "distance_absolute_error": np.abs(distance_signed),
        "pico_angle": pico_angle,
        "nokov_angle": nokov_angle,
        "angle_signed_error": angle_signed,
        "angle_absolute_error": np.abs(angle_signed),
        "windows": windows,
    }


def write_initial_metrics(path: Path, results: dict[str, dict[str, Any]]) -> None:
    fields = [
        "pair", "pico_timestamp_ns", "time_from_baseline_s", "nokov_target_relative_s",
        "interpolation_gap_ms", "pico_displacement_mm", "nokov_displacement_mm",
        "displacement_signed_error_mm", "displacement_absolute_error_mm",
        "pico_rotation_angle_deg", "nokov_rotation_angle_deg",
        "rotation_angle_signed_error_deg", "rotation_angle_absolute_error_deg",
    ]
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for name, result in results.items():
            data = result["data"]
            for index in range(len(data.pico_relative_s)):
                writer.writerow({
                    "pair": name,
                    "pico_timestamp_ns": int(data.pico_timestamps_ns[index]),
                    "time_from_baseline_s": f"{data.pico_relative_s[index] - data.pico_relative_s[0]:.9f}",
                    "nokov_target_relative_s": f"{data.nokov_target_relative_s[index]:.9f}",
                    "interpolation_gap_ms": f"{data.maximum_bracket_gap_s[index] * 1000.0:.6f}",
                    "pico_displacement_mm": f"{result['pico_distance'][index] * 1000.0:.6f}",
                    "nokov_displacement_mm": f"{result['nokov_distance'][index] * 1000.0:.6f}",
                    "displacement_signed_error_mm": f"{result['distance_signed_error'][index] * 1000.0:.6f}",
                    "displacement_absolute_error_mm": f"{result['distance_absolute_error'][index] * 1000.0:.6f}",
                    "pico_rotation_angle_deg": f"{np.degrees(result['pico_angle'][index]):.6f}",
                    "nokov_rotation_angle_deg": f"{np.degrees(result['nokov_angle'][index]):.6f}",
                    "rotation_angle_signed_error_deg": f"{np.degrees(result['angle_signed_error'][index]):.6f}",
                    "rotation_angle_absolute_error_deg": f"{np.degrees(result['angle_absolute_error'][index]):.6f}",
                })


def write_window_metrics(path: Path, results: dict[str, dict[str, Any]]) -> None:
    fields = [
        "pair", "window_s", "begin_time_s", "end_time_s", "actual_window_s",
        "pico_distance_mm", "nokov_distance_mm", "distance_signed_error_mm",
        "distance_absolute_error_mm", "pico_rotation_angle_deg", "nokov_rotation_angle_deg",
        "rotation_angle_signed_error_deg", "rotation_angle_absolute_error_deg",
    ]
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for name, result in results.items():
            time_s = result["data"].pico_relative_s
            for window in result["windows"].values():
                for index, (begin, end) in enumerate(zip(window["begin"], window["end"], strict=True)):
                    writer.writerow({
                        "pair": name,
                        "window_s": f"{window['window_s']:.6f}",
                        "begin_time_s": f"{time_s[begin] - time_s[0]:.9f}",
                        "end_time_s": f"{time_s[end] - time_s[0]:.9f}",
                        "actual_window_s": f"{window['actual_window_s'][index]:.9f}",
                        "pico_distance_mm": f"{window['pico_distance'][index] * 1000.0:.6f}",
                        "nokov_distance_mm": f"{window['nokov_distance'][index] * 1000.0:.6f}",
                        "distance_signed_error_mm": f"{window['distance_signed_error'][index] * 1000.0:.6f}",
                        "distance_absolute_error_mm": f"{window['distance_absolute_error'][index] * 1000.0:.6f}",
                        "pico_rotation_angle_deg": f"{np.degrees(window['pico_angle'][index]):.6f}",
                        "nokov_rotation_angle_deg": f"{np.degrees(window['nokov_angle'][index]):.6f}",
                        "rotation_angle_signed_error_deg": f"{np.degrees(window['angle_signed_error'][index]):.6f}",
                        "rotation_angle_absolute_error_deg": f"{np.degrees(window['angle_absolute_error'][index]):.6f}",
                    })


def save_plots(output: Path, results: dict[str, dict[str, Any]]) -> None:
    import matplotlib.pyplot as plt

    names = list(results)
    figure, axes = plt.subplots(2, len(names), figsize=(7.2 * len(names), 8), squeeze=False)
    for column, name in enumerate(names):
        result = results[name]
        time_s = result["data"].pico_relative_s - result["data"].pico_relative_s[0]
        axes[0, column].plot(time_s, result["pico_distance"] * 1000.0, label="PICO")
        axes[0, column].plot(time_s, result["nokov_distance"] * 1000.0, "--", label="NOKOV")
        axes[0, column].set_title(f"{name}: displacement magnitude from initial frame")
        axes[0, column].set_ylabel("distance (mm)")
        axes[1, column].plot(time_s, np.degrees(result["pico_angle"]), label="PICO")
        axes[1, column].plot(time_s, np.degrees(result["nokov_angle"]), "--", label="NOKOV")
        axes[1, column].set_title(f"{name}: rotation magnitude from initial frame")
        axes[1, column].set_ylabel("angle (deg)")
        axes[1, column].set_xlabel("time from baseline (s)")
        for axis in axes[:, column]:
            axis.grid(alpha=0.3)
            axis.legend()
    figure.tight_layout()
    figure.savefig(output / "motion_magnitudes.png", dpi=160)
    plt.close(figure)

    figure, axes = plt.subplots(2, len(names), figsize=(7.2 * len(names), 8), squeeze=False)
    for column, name in enumerate(names):
        result = results[name]
        time_s = result["data"].pico_relative_s - result["data"].pico_relative_s[0]
        axes[0, column].plot(time_s, result["distance_absolute_error"] * 1000.0)
        axes[0, column].set_title(f"{name}: displacement-magnitude error")
        axes[0, column].set_ylabel("absolute error (mm)")
        axes[1, column].plot(time_s, np.degrees(result["angle_absolute_error"]))
        axes[1, column].set_title(f"{name}: rotation-angle error")
        axes[1, column].set_ylabel("absolute error (deg)")
        axes[1, column].set_xlabel("time from baseline (s)")
        for axis in axes[:, column]:
            axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(output / "motion_magnitude_errors.png", dpi=160)
    plt.close(figure)


def make_report(
    session: Path, sync_path: Path, sync_status: str,
    pairs: list[dict[str, str]], results: dict[str, dict[str, Any]],
    nokov_pose_csv: Path | None = None, motion_reference: str = "tracker-world",
) -> dict[str, Any]:
    pair_reports: dict[str, Any] = {}
    for pair in pairs:
        name = pair["name"]
        result = results[name]
        window_reports: dict[str, Any] = {}
        for key, window in result["windows"].items():
            window_reports[key] = {
                "window_s": window["window_s"],
                "sample_count": int(len(window["begin"])),
                "displacement_magnitude_absolute_error_mm": metric_summary(
                    window["distance_absolute_error"], 1000.0
                ),
                "displacement_magnitude_signed_error_mm": signed_summary(
                    window["distance_signed_error"], 1000.0
                ),
                "rotation_angle_absolute_error_deg": metric_summary(
                    window["angle_absolute_error"], 180.0 / np.pi
                ),
                "rotation_angle_signed_error_deg": signed_summary(
                    window["angle_signed_error"], 180.0 / np.pi
                ),
            }
        pair_reports[name] = {
            "pico_tracker_serial": pair["serial"],
            "nokov_tracker_rigid_body": pair["rigid"],
            "sample_count": int(len(result["data"].pico_relative_s)),
            "from_initial_frame": {
                "displacement_magnitude_absolute_error_mm": metric_summary(
                    result["distance_absolute_error"], 1000.0
                ),
                "displacement_magnitude_signed_error_mm": signed_summary(
                    result["distance_signed_error"], 1000.0
                ),
                "rotation_angle_absolute_error_deg": metric_summary(
                    result["angle_absolute_error"], 180.0 / np.pi
                ),
                "rotation_angle_signed_error_deg": signed_summary(
                    result["angle_signed_error"], 180.0 / np.pi
                ),
            },
            "windowed_rpe": window_reports,
        }
    review_reasons = []
    if sync_status != "ok":
        review_reasons.append(f"同步报告状态为 {sync_status!r}，本次按诊断选项继续。")
    relative_pose = (
        "H(t) = inverse(T_world_head(t)) * T_world_tracker(t); "
        "Delta_H(t) = inverse(H(0)) * H(t), separately in each system"
        if motion_reference == "head-relative" else
        "Delta_T(t) = inverse(T(0)) * T(t), separately in each system"
    )
    return {
        "schema": "pico_tracker_nokov_local_motion_magnitude_evaluation_v1",
        "status": "ok" if not review_reasons else "needs_review",
        "important": (
            "Coordinate-free scalar motion-magnitude comparison. No PICO-to-NOKOV "
            "world transform, Q axis mapping, mount extrinsic or TCP transform is used."
        ),
        "definition": {
            "motion_reference": motion_reference,
            "relative_pose": relative_pose,
            "displacement_error": "abs(norm(trans(Delta_T_P)) - norm(trans(Delta_T_N)))",
            "rotation_error": "abs(angle(rot(Delta_T_P)) - angle(rot(Delta_T_N)))",
            "windowed_rpe": "same scalar comparison over fixed t -> t + dt windows",
        },
        "interpretation_boundary": (
            "This evaluates scalar motion-amplitude consistency, not XYZ direction or full "
            "6DoF pose equality. Translation magnitude remains dependent on the chosen "
            "Tracker/rigid origins when rotation occurs."
        ),
        "review_reasons": review_reasons,
        "pairs": pair_reports,
        "source": {
            "session_dir": str(session),
            "sync_json": str(sync_path),
            "sync_status": sync_status,
            "motion_reference": motion_reference,
            "nokov_rigid_body_csv": (
                str(nokov_pose_csv.resolve()) if nokov_pose_csv else
                str(session / "nokov" / "nokov_rigid_bodies.csv")
            ),
            "axis_mapping_json": None,
            "mount_extrinsic_json": None,
        },
        "files": {
            "initial_frame_metrics": "initial_frame_magnitude_metrics.csv",
            "windowed_metrics": "windowed_motion_magnitude_metrics.csv",
            "magnitude_plot": "motion_magnitudes.png",
            "error_plot": "motion_magnitude_errors.png",
            "chinese_report": "local_motion_magnitude_report_zh.md",
        },
    }


def write_chinese_report(path: Path, report: dict[str, Any]) -> None:
    reference = report["definition"]["motion_reference"]
    reference_text = (
        "先在两套系统内分别构造头显到 Tracker 的相对位姿，再以各自第一帧归零。"
        if reference == "head-relative" else
        "直接使用两套系统各自的 Tracker/刚体世界位姿，再以各自第一帧归零。"
    )
    lines = [
        "# PICO Tracker—NOKOV 局部运动模长误差报告",
        "",
        f"- 状态：`{report['status']}`",
        "- 不使用 PICO—NOKOV 世界变换、Q、安装外参或 TCP 外参。",
        f"- 运动参考模式：`{reference}`。{reference_text}",
        "- 两套系统分别计算相对运动，只比较位移模长和旋转角。",
        "",
        "## 相对初始帧结果",
        "",
        "| side | displacement mean (mm) | RMS (mm) | P95 (mm) | max (mm) | rotation mean (deg) | RMS (deg) | P95 (deg) | max (deg) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, pair in report["pairs"].items():
        values = pair["from_initial_frame"]
        p = values["displacement_magnitude_absolute_error_mm"]
        r = values["rotation_angle_absolute_error_deg"]
        lines.append(
            f"| {name} | {p['mean']:.3f} | {p['rms']:.3f} | {p['p95']:.3f} | {p['max']:.3f} "
            f"| {r['mean']:.3f} | {r['rms']:.3f} | {r['p95']:.3f} | {r['max']:.3f} |"
        )
    lines.extend(["", "## 固定时间窗口结果", ""])
    for name, pair in report["pairs"].items():
        lines.extend([
            f"### {name}", "",
            "| window (s) | displacement mean (mm) | P95 (mm) | rotation mean (deg) | P95 (deg) |",
            "|---:|---:|---:|---:|---:|",
        ])
        for window in pair["windowed_rpe"].values():
            p = window["displacement_magnitude_absolute_error_mm"]
            r = window["rotation_angle_absolute_error_deg"]
            lines.append(
                f"| {window['window_s']:g} | {p['mean']:.3f} | {p['p95']:.3f} "
                f"| {r['mean']:.3f} | {r['p95']:.3f} |"
            )
        lines.append("")
    if report["review_reasons"]:
        lines.extend(["## 需要复核", ""])
        lines.extend(f"- {reason}" for reason in report["review_reasons"])
        lines.append("")
    lines.extend([
        "## 解释边界", "",
        "该指标不检查运动方向：方向相反但模长相同的运动会得到零标量误差。",
        "旋转角对世界坐标系和固定安装朝向不敏感；位置模长在混合旋转中仍与两套系统各自选择的原点有关。",
        "",
    ])
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    args = parse_args()
    windows_s = args.window_s or [0.1, 1.0, 5.0]
    if args.max_interpolation_gap_s <= 0 or any(value <= 0 for value in windows_s):
        print("[FAIL] interpolation gap and windows must be positive", file=sys.stderr)
        return 2
    try:
        pairs = parse_pairs(args.pair)
        session = args.session_dir.resolve()
        sync_path = (
            args.sync_json or session / "synchronization" / "pico_nokov_sync.json"
        ).resolve()
        sync = json.loads(sync_path.read_text(encoding="utf-8-sig"))
        sync_status = str(sync.get("status", "unknown"))
        if sync_status != "ok" and not args.allow_needs_review_sync:
            raise RuntimeError(
                "synchronization status is not ok; use --allow-needs-review-sync "
                "for diagnostic evaluation"
            )
        output = (
            args.output_dir or session / "evaluation" / "pico_tracker_motion_magnitude"
        ).resolve()
        output.mkdir(parents=True, exist_ok=True)
        results: dict[str, dict[str, Any]] = {}
        for pair in pairs:
            data = build_aligned_pair(
                session, sync, pair["serial"], args.nokov_head_rigid_body,
                pair["rigid"], args.max_interpolation_gap_s,
                nokov_pose_csv=args.nokov_rigid_body_csv,
            )
            if args.motion_reference == "head-relative":
                data = replace(
                    data,
                    pico_tracker=relative_transforms(data.pico_head, data.pico_tracker),
                    nokov_tracker_rigid=relative_transforms(
                        data.nokov_head_rigid, data.nokov_tracker_rigid
                    ),
                )
            results[pair["name"]] = evaluate_pair(data, sorted(set(windows_s)))
        report = make_report(
            session, sync_path, sync_status, pairs, results,
            args.nokov_rigid_body_csv, args.motion_reference,
        )
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] motion-magnitude evaluation failed: {exc}", file=sys.stderr)
        return 2

    write_initial_metrics(output / "initial_frame_magnitude_metrics.csv", results)
    write_window_metrics(output / "windowed_motion_magnitude_metrics.csv", results)
    if not args.no_plot:
        try:
            import matplotlib.pyplot as plt
            plt.switch_backend("Agg")
            save_plots(output, results)
        except (ImportError, RuntimeError) as exc:
            print(f"[FAIL] plotting failed: {exc}", file=sys.stderr)
            return 2
    else:
        report["files"]["magnitude_plot"] = None
        report["files"]["error_plot"] = None
    (output / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    write_chinese_report(output / "local_motion_magnitude_report_zh.md", report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Motion-magnitude evaluation: {output / 'summary.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
