#!/usr/bin/env python3
"""Evaluate first-frame-zeroed PICO Tracker trajectories against NOKOV.

This is deliberately independent from the mount-extrinsic evaluation route.
It uses only synchronized poses and Q_N<-P, the rotation mapping PICO FLU world
vectors into NOKOV world axes.  It does not load a world-origin translation,
T_Bs_Ts, T_BH_H, or Tracker-to-TCP transforms.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import build_aligned_pair, metric_summary, write_json


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--axis-mapping-json", type=Path, required=True)
    parser.add_argument("--sync-json", type=Path)
    parser.add_argument(
        "--pair", action="append", required=True,
        metavar="NAME,PICO_SERIAL,NOKOV_RIGID",
        help="repeat for left and right Tracker",
    )
    parser.add_argument("--nokov-head-rigid-body", default="pico_hmd")
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--max-p95-position-mm", type=float, default=30.0)
    parser.add_argument("--max-p95-rotation-deg", type=float, default=5.0)
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument(
        "--allow-needs-review-sync", action="store_true",
        help="diagnostic only: continue when synchronization is needs_review",
    )
    parser.add_argument(
        "--allow-needs-review-axis-mapping", action="store_true",
        help="diagnostic only: continue when the Q report is needs_review",
    )
    return parser.parse_args()


def parse_pairs(values: list[str]) -> list[dict[str, str]]:
    result = []
    seen_names: set[str] = set()
    seen_serials: set[str] = set()
    for value in values:
        parts = [part.strip() for part in value.split(",")]
        if len(parts) != 3 or not all(parts):
            raise RuntimeError(
                f"invalid --pair {value!r}; expected NAME,PICO_SERIAL,NOKOV_RIGID"
            )
        name, serial, rigid = parts
        if name in seen_names or serial in seen_serials:
            raise RuntimeError(f"duplicate pair name or serial in {value!r}")
        seen_names.add(name)
        seen_serials.add(serial)
        result.append({"name": name, "serial": serial, "rigid": rigid})
    return result


def load_axis_mapping(path: Path) -> tuple[dict[str, Any], np.ndarray]:
    payload = json.loads(path.read_text(encoding="utf-8-sig"))
    if payload.get("schema") != "pico_nokov_world_axis_mapping_v1":
        raise RuntimeError("unsupported axis-mapping JSON schema")
    matrix = np.asarray(payload["Q_nokov_from_pico"]["matrix"], dtype=np.float64)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise RuntimeError("axis mapping Q must be a finite 3x3 matrix")
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6):
        raise RuntimeError("axis mapping Q is not orthonormal")
    if not np.isclose(np.linalg.det(matrix), 1.0, atol=1e-6):
        raise RuntimeError("axis mapping Q must be a proper rotation")
    return payload, matrix


def axis_summary(values_m: np.ndarray) -> dict[str, dict[str, float]]:
    result: dict[str, dict[str, float]] = {}
    for index, name in enumerate(("x", "y", "z")):
        values = values_m[:, index] * 1000.0
        absolute = np.abs(values)
        result[name] = {
            "mean_signed_mm": float(np.mean(values)),
            "median_signed_mm": float(np.median(values)),
            "rms_mm": float(np.sqrt(np.mean(values**2))),
            "p95_absolute_mm": float(np.percentile(absolute, 95)),
            "max_absolute_mm": float(np.max(absolute)),
        }
    return result


def evaluate_pair(data: Any, q_nokov_from_pico: np.ndarray) -> dict[str, Any]:
    pico_position = data.pico_tracker[:, :3, 3]
    nokov_position = data.nokov_tracker_rigid[:, :3, 3]
    pico_delta_position = (pico_position - pico_position[0]) @ q_nokov_from_pico.T
    nokov_delta_position = nokov_position - nokov_position[0]
    position_error_vector = pico_delta_position - nokov_delta_position
    position_error = np.linalg.norm(position_error_vector, axis=1)

    pico_rotation = data.pico_tracker[:, :3, :3]
    nokov_rotation = data.nokov_tracker_rigid[:, :3, :3]
    pico_delta_rotation = pico_rotation @ pico_rotation[0].T
    nokov_delta_rotation = nokov_rotation @ nokov_rotation[0].T
    mapped_pico_delta_rotation = (
        q_nokov_from_pico[None]
        @ pico_delta_rotation
        @ q_nokov_from_pico.T[None]
    )
    rotation_error_matrix = (
        np.swapaxes(nokov_delta_rotation, 1, 2) @ mapped_pico_delta_rotation
    )
    rotation_error_rotvec = Rotation.from_matrix(rotation_error_matrix).as_rotvec()
    rotation_error = np.linalg.norm(rotation_error_rotvec, axis=1)
    return {
        "data": data,
        "pico_delta_position": pico_delta_position,
        "nokov_delta_position": nokov_delta_position,
        "position_error_vector": position_error_vector,
        "position_error": position_error,
        "pico_delta_rotation": mapped_pico_delta_rotation,
        "nokov_delta_rotation": nokov_delta_rotation,
        "rotation_error_rotvec": rotation_error_rotvec,
        "rotation_error": rotation_error,
    }


def write_metrics(path: Path, results: dict[str, dict[str, Any]]) -> None:
    fields = [
        "pair", "pico_timestamp_ns", "time_from_baseline_s", "nokov_target_relative_s",
        "interpolation_gap_ms",
        *[f"pico_delta_{axis}_m" for axis in "xyz"],
        *[f"nokov_delta_{axis}_m" for axis in "xyz"],
        *[f"position_error_{axis}_mm" for axis in "xyz"],
        "position_error_norm_mm",
        *[f"pico_delta_q{axis}" for axis in "xyzw"],
        *[f"nokov_delta_q{axis}" for axis in "xyzw"],
        *[f"rotation_error_r{axis}_deg" for axis in "xyz"],
        "rotation_error_angle_deg",
    ]
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for name, result in results.items():
            data = result["data"]
            pico_quat = Rotation.from_matrix(result["pico_delta_rotation"]).as_quat()
            nokov_quat = Rotation.from_matrix(result["nokov_delta_rotation"]).as_quat()
            rotvec_deg = np.degrees(result["rotation_error_rotvec"])
            for index in range(len(data.pico_relative_s)):
                row: dict[str, Any] = {
                    "pair": name,
                    "pico_timestamp_ns": int(data.pico_timestamps_ns[index]),
                    "time_from_baseline_s": f"{data.pico_relative_s[index] - data.pico_relative_s[0]:.9f}",
                    "nokov_target_relative_s": f"{data.nokov_target_relative_s[index]:.9f}",
                    "interpolation_gap_ms": f"{data.maximum_bracket_gap_s[index] * 1000.0:.6f}",
                    "position_error_norm_mm": f"{result['position_error'][index] * 1000.0:.6f}",
                    "rotation_error_angle_deg": f"{np.degrees(result['rotation_error'][index]):.6f}",
                }
                for axis_index, axis in enumerate("xyz"):
                    row[f"pico_delta_{axis}_m"] = f"{result['pico_delta_position'][index, axis_index]:.9f}"
                    row[f"nokov_delta_{axis}_m"] = f"{result['nokov_delta_position'][index, axis_index]:.9f}"
                    row[f"position_error_{axis}_mm"] = f"{result['position_error_vector'][index, axis_index] * 1000.0:.6f}"
                    row[f"rotation_error_r{axis}_deg"] = f"{rotvec_deg[index, axis_index]:.6f}"
                for quat_index, axis in enumerate("xyzw"):
                    row[f"pico_delta_q{axis}"] = f"{pico_quat[index, quat_index]:.9f}"
                    row[f"nokov_delta_q{axis}"] = f"{nokov_quat[index, quat_index]:.9f}"
                writer.writerow(row)


def save_plots(output: Path, results: dict[str, dict[str, Any]]) -> None:
    import matplotlib.pyplot as plt

    names = list(results)
    figure, axes = plt.subplots(2, len(names), figsize=(7.2 * len(names), 8), squeeze=False)
    for column, name in enumerate(names):
        result = results[name]
        time_s = result["data"].pico_relative_s - result["data"].pico_relative_s[0]
        axes[0, column].plot(time_s, result["position_error"] * 1000.0, color="black")
        axes[0, column].set_title(f"{name}: position increment error")
        axes[0, column].set_ylabel("norm (mm)")
        for index, (axis_name, color) in enumerate(zip("XYZ", ("r", "g", "b"), strict=True)):
            axes[1, column].plot(
                time_s, result["position_error_vector"][:, index] * 1000.0,
                color=color, label=axis_name,
            )
        axes[1, column].set_ylabel("signed component (mm)")
        axes[1, column].set_xlabel("time from baseline (s)")
        axes[1, column].legend(ncol=3)
    for axis in axes.flat:
        axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(output / "incremental_position_errors.png", dpi=160)
    plt.close(figure)

    figure, axes = plt.subplots(2, len(names), figsize=(7.2 * len(names), 8), squeeze=False)
    for column, name in enumerate(names):
        result = results[name]
        time_s = result["data"].pico_relative_s - result["data"].pico_relative_s[0]
        axes[0, column].plot(time_s, np.degrees(result["rotation_error"]), color="black")
        axes[0, column].set_title(f"{name}: rotation increment error")
        axes[0, column].set_ylabel("angle (deg)")
        rotvec_deg = np.degrees(result["rotation_error_rotvec"])
        for index, (axis_name, color) in enumerate(zip("XYZ", ("r", "g", "b"), strict=True)):
            axes[1, column].plot(time_s, rotvec_deg[:, index], color=color, label=axis_name)
        axes[1, column].set_ylabel("rotation-vector component (deg)")
        axes[1, column].set_xlabel("time from baseline (s)")
        axes[1, column].legend(ncol=3)
    for axis in axes.flat:
        axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(output / "incremental_rotation_errors.png", dpi=160)
    plt.close(figure)

    figure = plt.figure(figsize=(12, 8))
    axis = figure.add_subplot(111, projection="3d")
    for name, result in results.items():
        axis.plot(*result["pico_delta_position"].T, label=f"{name} PICO increment")
        axis.plot(
            *result["nokov_delta_position"].T,
            linestyle="--", label=f"{name} NOKOV increment",
        )
    axis.set_xlabel("NOKOV-axis X increment (m)")
    axis.set_ylabel("NOKOV-axis Y increment (m)")
    axis.set_zlabel("NOKOV-axis Z increment (m)")
    axis.set_title("First-frame-zeroed Tracker/rigid-origin trajectories")
    axis.legend()
    figure.tight_layout()
    figure.savefig(output / "incremental_trajectories.png", dpi=160)
    plt.close(figure)


def write_chinese_report(path: Path, report: dict[str, Any]) -> None:
    lines = [
        "# PICO Tracker—NOKOV 初始帧增量误差报告",
        "",
        f"- 评价状态：`{report['status']}`",
        f"- 阈值判断：`{report['metric_threshold_status']}`",
        f"- 评价 session：`{report['source']['evaluation_session']}`",
        f"- 轴向映射：`{report['source']['axis_mapping_json']}`",
        "- 不使用世界原点平移、Tracker 安装外参、头显安装外参或 TCP 外参。",
        "",
        "## 指标定义",
        "",
        "位置使用各自第一帧归零后的刚体/Tracker 原点轨迹；PICO 位移向量仅通过 Q 转到 NOKOV 轴向。",
        "旋转使用 `R(t) R(t0)^T`，PICO 结果通过 `Q ΔR Q^T` 转到 NOKOV 轴向。",
        "",
        "## 结果",
        "",
        "| side | position mean (mm) | RMS (mm) | P95 (mm) | max (mm) | rotation mean (deg) | RMS (deg) | P95 (deg) | max (deg) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, pair in report["pairs"].items():
        p = pair["position_increment_error_mm"]
        r = pair["rotation_increment_error_deg"]
        lines.append(
            f"| {name} | {p['mean']:.3f} | {p['rms']:.3f} | {p['p95']:.3f} | {p['max']:.3f} "
            f"| {r['mean']:.3f} | {r['rms']:.3f} | {r['p95']:.3f} | {r['max']:.3f} |"
        )
    if report["review_reasons"]:
        lines.extend(["", "## 需要复核", ""])
        lines.extend(f"- {reason}" for reason in report["review_reasons"])
    lines.extend([
        "",
        "## 结果解释边界",
        "",
        "这是两套系统分别相对首帧归零后的轨迹增量一致性，不评价绝对世界原点、绝对设备中心或固定安装偏移。",
        "位置结果比较两套系统各自报告原点的归零轨迹；旋转结果比较世界表达的相对旋转。",
        "",
    ])
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    args = parse_args()
    if min(
        args.max_interpolation_gap_s,
        args.max_p95_position_mm,
        args.max_p95_rotation_deg,
    ) <= 0:
        print("[FAIL] gaps and thresholds must be positive", file=sys.stderr)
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
                "for a diagnostic evaluation"
            )
        axis_payload, q = load_axis_mapping(args.axis_mapping_json.resolve())
        axis_status = str(axis_payload.get("status", "unknown"))
        if axis_status != "ok" and not args.allow_needs_review_axis_mapping:
            raise RuntimeError(
                "axis mapping status is not ok; use --allow-needs-review-axis-mapping "
                "for a diagnostic evaluation"
            )
        output = (
            args.output_dir or session / "evaluation" / "pico_tracker_incremental"
        ).resolve()
        output.mkdir(parents=True, exist_ok=True)
        results: dict[str, dict[str, Any]] = {}
        for pair in pairs:
            data = build_aligned_pair(
                session, sync, pair["serial"], args.nokov_head_rigid_body,
                pair["rigid"], args.max_interpolation_gap_s,
                nokov_pose_csv=args.nokov_rigid_body_csv,
            )
            results[pair["name"]] = evaluate_pair(data, q)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] incremental evaluation failed: {exc}", file=sys.stderr)
        return 2

    metrics_path = output / "incremental_frame_metrics.csv"
    write_metrics(metrics_path, results)
    if not args.no_plot:
        try:
            import matplotlib.pyplot as plt
            plt.switch_backend("Agg")
            save_plots(output, results)
        except (ImportError, RuntimeError) as exc:
            print(f"[FAIL] plotting failed: {exc}", file=sys.stderr)
            return 2

    pair_reports = {}
    threshold_flags = []
    for pair in pairs:
        name = pair["name"]
        result = results[name]
        position = metric_summary(result["position_error"], 1000.0)
        rotation = metric_summary(result["rotation_error"], 180.0 / np.pi)
        passed = bool(
            position["p95"] <= args.max_p95_position_mm
            and rotation["p95"] <= args.max_p95_rotation_deg
        )
        threshold_flags.append(passed)
        pair_reports[name] = {
            "metric_threshold_status": "pass" if passed else "fail",
            "pico_tracker_serial": pair["serial"],
            "nokov_tracker_rigid_body": pair["rigid"],
            "sample_count": len(result["data"].pico_relative_s),
            "baseline": {
                "pico_timestamp_ns": int(result["data"].pico_timestamps_ns[0]),
                "pico_relative_s": float(result["data"].pico_relative_s[0]),
                "nokov_target_relative_s": float(result["data"].nokov_target_relative_s[0]),
            },
            "position_increment_error_mm": position,
            "position_error_by_nokov_axis": axis_summary(result["position_error_vector"]),
            "rotation_increment_error_deg": rotation,
            "endpoint_position_error_mm": float(result["position_error"][-1] * 1000.0),
            "endpoint_rotation_error_deg": float(np.degrees(result["rotation_error"][-1])),
        }

    review_reasons = []
    if sync_status != "ok":
        review_reasons.append(f"同步报告状态为 {sync_status!r}，本次使用诊断允许选项继续。")
    axis_source = Path(axis_payload.get("source", {}).get("session_dir", "")).resolve()
    if axis_source == session:
        review_reasons.append("轴向 Q 与 Tracker 增量评价来自同一个 session；本次不是独立验证。")
    if axis_status != "ok":
        review_reasons.append(f"轴向映射报告状态为 {axis_status!r}。")
    threshold_status = "pass" if threshold_flags and all(threshold_flags) else "fail"
    status = "needs_review" if review_reasons else threshold_status
    report = {
        "schema": "pico_tracker_nokov_incremental_evaluation_v1",
        "status": status,
        "metric_threshold_status": threshold_status,
        "important": (
            "First-frame-zeroed trajectory increments using Q axis rotation only. "
            "No world-origin translation or rigid-to-Tracker/head/TCP mount extrinsic is used."
        ),
        "definition": {
            "position": "delta_p(t) = p(t) - p(t0); delta_p_P_in_N = Q_N_P * delta_p_P",
            "rotation": "delta_R(t) = R(t) * R(t0)^T; delta_R_P_in_N = Q_N_P * delta_R_P * Q_N_P^T",
            "position_error": "delta_p_P_in_N - delta_p_N",
            "rotation_error": "angle(delta_R_N^T * delta_R_P_in_N)",
        },
        "Q_nokov_from_pico": axis_payload["Q_nokov_from_pico"],
        "acceptance": {
            "position_increment_p95_mm_max": args.max_p95_position_mm,
            "rotation_increment_p95_deg_max": args.max_p95_rotation_deg,
        },
        "review_reasons": review_reasons,
        "pairs": pair_reports,
        "source": {
            "evaluation_session": str(session),
            "sync_json": str(sync_path),
            "sync_status": sync_status,
            "axis_mapping_json": str(args.axis_mapping_json.resolve()),
            "axis_mapping_status": axis_status,
        },
        "files": {
            "frame_metrics": metrics_path.name,
            "position_error_plot": None if args.no_plot else "incremental_position_errors.png",
            "rotation_error_plot": None if args.no_plot else "incremental_rotation_errors.png",
            "trajectory_plot": None if args.no_plot else "incremental_trajectories.png",
            "trajectory_video": (
                "incremental_trajectories.mp4"
                if (output / "incremental_trajectories.mp4").exists() else None
            ),
            "trajectory_gif": (
                "incremental_trajectories.gif"
                if (output / "incremental_trajectories.gif").exists() else None
            ),
            "chinese_report": "incremental_ground_truth_report_zh.md",
        },
    }
    summary_path = output / "summary.json"
    write_json(summary_path, report)
    write_chinese_report(output / "incremental_ground_truth_report_zh.md", report)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Incremental evaluation summary: {summary_path}")
    return 0 if threshold_status == "pass" else 1


if __name__ == "__main__":
    raise SystemExit(main())
