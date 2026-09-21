#!/usr/bin/env python3
"""Compare PICO headset and NOKOV headset-rigid relative motion magnitudes."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

from evaluate_pico_tracker_motion_magnitude_nokov import (
    evaluate_pair,
    save_plots,
    signed_summary,
    write_initial_metrics,
    write_window_metrics,
)
from pico_tracker_validation_core import (
    interpolate_pose_series,
    load_nokov_pose_csv,
    load_pico_pose_csv,
    metric_summary,
    pose_matrices,
    remap_pico_raw_to_flu,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--sync-json", type=Path)
    parser.add_argument("--nokov-head-rigid-body", default="pico_hmd")
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument(
        "--window-s", action="append", type=float,
        help="relative-motion window in seconds; repeat as needed (default: 0.1,1,5)",
    )
    parser.add_argument("--allow-needs-review-sync", action="store_true")
    return parser.parse_args()


def build_aligned_head(
    session: Path,
    sync: dict[str, Any],
    nokov_rigid_body: str,
    nokov_csv: Path,
    max_gap_s: float,
) -> SimpleNamespace:
    mapping = sync["time_mapping"]
    pico_origin = int(mapping["pico_origin_timestamp_ns"])
    nokov_origin = int(mapping["nokov_origin_timestamp_raw"])
    nokov_scale = float(mapping["nokov_seconds_per_timestamp_unit"])
    a = float(mapping.get("a", 1.0))
    b_s = float(mapping["b_s"])

    pico = remap_pico_raw_to_flu(
        load_pico_pose_csv(session / "pico" / "pico_head_poses.csv")
    )
    nokov = load_nokov_pose_csv(
        nokov_csv, nokov_rigid_body, str(mapping["nokov_origin_field"])
    )
    pico_relative = (pico.timestamps - pico_origin).astype(np.float64) * 1e-9
    target_nokov = a * pico_relative + b_s
    nokov_relative = (
        nokov.timestamps - nokov_origin
    ).astype(np.float64) * nokov_scale
    nokov_at, valid, gap = interpolate_pose_series(
        nokov_relative, nokov, target_nokov, max_gap_s
    )
    if int(np.count_nonzero(valid)) < 30:
        raise RuntimeError(
            f"only {np.count_nonzero(valid)} aligned headset samples for {nokov_rigid_body!r}"
        )
    return SimpleNamespace(
        pico_timestamps_ns=pico.timestamps[valid],
        pico_relative_s=pico_relative[valid],
        nokov_target_relative_s=target_nokov[valid],
        pico_tracker=pose_matrices(pico.subset(valid)),
        nokov_tracker_rigid=pose_matrices(nokov_at.subset(valid)),
        maximum_bracket_gap_s=gap[valid],
    )


def make_summary(
    session: Path,
    sync_path: Path,
    sync_status: str,
    nokov_csv: Path,
    rigid_body: str,
    result: dict[str, Any],
) -> dict[str, Any]:
    windowed: dict[str, Any] = {}
    for key, window in result["windows"].items():
        windowed[key] = {
            "window_s": window["window_s"],
            "sample_count": int(len(window["begin"])),
            "translation_magnitude_error_mm": metric_summary(
                window["distance_absolute_error"], 1000.0
            ),
            "translation_signed_error_mm": signed_summary(
                window["distance_signed_error"], 1000.0
            ),
            "rotation_angle_error_deg": metric_summary(
                window["angle_absolute_error"], 180.0 / np.pi
            ),
            "rotation_signed_error_deg": signed_summary(
                window["angle_signed_error"], 180.0 / np.pi
            ),
        }
    return {
        "schema": "pico_head_nokov_relative_motion_magnitude_v1",
        "status": "ok" if sync_status == "ok" else "needs_review",
        "definition": {
            "relative_pose": (
                "For PICO headset and NOKOV headset rigid separately, "
                "Delta_T(t)=inverse(T(0))*T(t)."
            ),
            "translation_error": (
                "abs(norm(trans(Delta_T_PICO))-norm(trans(Delta_T_NOKOV)))"
            ),
            "rotation_error": (
                "abs(angle(rot(Delta_T_PICO))-angle(rot(Delta_T_NOKOV)))"
            ),
            "world_or_mount_transform_used": False,
        },
        "interpretation_boundary": (
            "Rotation-angle magnitude is invariant to a fixed mount rotation. "
            "Translation magnitude can contain lever-arm motion because the NOKOV rigid "
            "origin and PICO headset origin are not the same physical point."
        ),
        "inputs": {
            "session": str(session),
            "sync_json": str(sync_path),
            "sync_status": sync_status,
            "pico_head_csv": str(session / "pico" / "pico_head_poses.csv"),
            "nokov_rigid_body_csv": str(nokov_csv),
            "nokov_head_rigid_body": rigid_body,
            "sample_count": int(len(result["data"].pico_relative_s)),
        },
        "from_initial_frame": {
            "translation_magnitude_error_mm": metric_summary(
                result["distance_absolute_error"], 1000.0
            ),
            "translation_signed_error_mm": signed_summary(
                result["distance_signed_error"], 1000.0
            ),
            "rotation_angle_error_deg": metric_summary(
                result["angle_absolute_error"], 180.0 / np.pi
            ),
            "rotation_signed_error_deg": signed_summary(
                result["angle_signed_error"], 180.0 / np.pi
            ),
        },
        "windowed_rpe": windowed,
        "files": {
            "initial_frame_metrics": "initial_frame_magnitude_metrics.csv",
            "windowed_metrics": "windowed_motion_magnitude_metrics.csv",
            "magnitude_plot": "motion_magnitudes.png",
            "error_plot": "motion_magnitude_errors.png",
            "report_zh": "pico_head_relative_motion_report_zh.md",
        },
    }


def write_report(path: Path, summary: dict[str, Any]) -> None:
    initial = summary["from_initial_frame"]
    translation = initial["translation_magnitude_error_mm"]
    rotation = initial["rotation_angle_error_deg"]
    lines = [
        "# PICO头显—NOKOV头显刚体相对增量误差",
        "",
        f"- 状态：`{summary['status']}`",
        f"- 有效同步样本：{summary['inputs']['sample_count']}",
        "- 两套系统分别以自己的首帧归零，不使用世界坐标变换或头显安装外参。",
        "",
        "## 相对首帧结果",
        "",
        "| 指标 | 中位数 | 均值 | P95 | 最大值 |",
        "|---|---:|---:|---:|---:|",
        f"| 平移增量模长误差 | {translation['median']:.3f} mm | {translation['mean']:.3f} mm | {translation['p95']:.3f} mm | {translation['max']:.3f} mm |",
        f"| 旋转增量角误差 | {rotation['median']:.3f} deg | {rotation['mean']:.3f} deg | {rotation['p95']:.3f} deg | {rotation['max']:.3f} deg |",
        "",
        "## 固定时间窗口RPE",
        "",
        "| 窗口 | 平移中位数 | 平移P95 | 旋转中位数 | 旋转P95 |",
        "|---:|---:|---:|---:|---:|",
    ]
    for window in summary["windowed_rpe"].values():
        t = window["translation_magnitude_error_mm"]
        r = window["rotation_angle_error_deg"]
        lines.append(
            f"| {window['window_s']:g} s | {t['median']:.3f} mm | {t['p95']:.3f} mm "
            f"| {r['median']:.3f} deg | {r['p95']:.3f} deg |"
        )
    lines.extend([
        "",
        "## 解释边界",
        "",
        "旋转角增量不受固定安装朝向影响。平移增量仍可能包含PICO头显原点与NOKOV刚体中心不重合造成的旋转杠杆臂位移，因此不能替代完成头显安装外参后的绝对位置ATE。",
        "",
    ])
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    args = parse_args()
    windows = sorted(set(args.window_s or [0.1, 1.0, 5.0]))
    if args.max_interpolation_gap_s <= 0 or any(value <= 0 for value in windows):
        print("[FAIL] interpolation gap and windows must be positive", file=sys.stderr)
        return 2
    try:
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
        nokov_csv = (
            args.nokov_rigid_body_csv
            or session / "nokov_cleaned" / "nokov_rigid_bodies_cleaned.csv"
        ).resolve()
        output = (
            args.output_dir or session / "evaluation" / "pico_head_motion_magnitude"
        ).resolve()
        output.mkdir(parents=True, exist_ok=True)
        data = build_aligned_head(
            session, sync, args.nokov_head_rigid_body, nokov_csv,
            args.max_interpolation_gap_s,
        )
        result = evaluate_pair(data, windows)
        results = {"head": result}
        summary = make_summary(
            session, sync_path, sync_status, nokov_csv,
            args.nokov_head_rigid_body, result,
        )
        write_initial_metrics(output / "initial_frame_magnitude_metrics.csv", results)
        write_window_metrics(output / "windowed_motion_magnitude_metrics.csv", results)
        save_plots(output, results)
        (output / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        write_report(output / "pico_head_relative_motion_report_zh.md", summary)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] PICO headset evaluation failed: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary["status"] == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
