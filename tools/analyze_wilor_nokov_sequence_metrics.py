#!/usr/bin/env python3
"""Evaluate full-sequence WiLoR motion with robust ATE and sliding-window RPE."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_wilor_nokov_motion import (
    TIP_INDICES,
    TIP_NAMES,
    _finite_summary,
    _project_reference,
)
from evaluate_wilor_against_nokov import (
    SIDES,
    _load_fusion_rows,
    _marker_reference_in_raw_imu,
    _select_fusion_hands,
)
from render_nokov_wilor_camera_alignment import read_csv


WINDOW_FRAMES = (1, 3, 15, 30)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", required=True, type=Path)
    parser.add_argument("--dataset", required=True, type=Path)
    parser.add_argument("--camera", default="camera2")
    parser.add_argument("--calibration-json", required=True, type=Path)
    parser.add_argument("--fusion", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--minimum-common-joints", type=int, default=12)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--max-fusion-hand-radius-m", type=float, default=0.35)
    return parser.parse_args()


def _write_csv(path: Path, rows: list[dict[str, Any]], fields: list[str]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _robust_bias(samples: list[dict[str, Any]], gt_key: str, pred_key: str) -> np.ndarray:
    differences = np.asarray([
        np.asarray(row[pred_key], dtype=np.float64)
        - np.asarray(row[gt_key], dtype=np.float64)
        for row in samples
    ])
    return np.median(differences, axis=0)


def _metadata(sample: dict[str, Any]) -> dict[str, Any]:
    return {
        key: sample[key]
        for key in ("sync_index", "timestamp_ns", "side", "fingertip")
        if key in sample
    }


def _ate_rows(
    samples: list[dict[str, Any]], gt_key: str, pred_key: str,
    bias: np.ndarray,
) -> list[dict[str, Any]]:
    result = []
    for sample in samples:
        gt = np.asarray(sample[gt_key], dtype=np.float64)
        prediction = np.asarray(sample[pred_key], dtype=np.float64)
        residual_mm = (prediction - gt - bias) * 1000.0
        result.append({
            **_metadata(sample),
            "bias_x_mm": float(bias[0] * 1000.0),
            "bias_y_mm": float(bias[1] * 1000.0),
            "bias_z_mm": float(bias[2] * 1000.0),
            "error_x_mm": float(residual_mm[0]),
            "error_y_mm": float(residual_mm[1]),
            "error_z_mm": float(residual_mm[2]),
            "ate_mm": float(np.linalg.norm(residual_mm)),
        })
    return result


def _rpe_rows(
    samples: list[dict[str, Any]], gt_key: str, pred_key: str,
    windows: tuple[int, ...] = WINDOW_FRAMES,
) -> list[dict[str, Any]]:
    by_sync = {int(row["sync_index"]): row for row in samples}
    result = []
    for window in windows:
        for sync_index in sorted(by_sync):
            previous = by_sync.get(sync_index - window)
            if previous is None:
                continue
            current = by_sync[sync_index]
            gt_delta = (
                np.asarray(current[gt_key], dtype=np.float64)
                - np.asarray(previous[gt_key], dtype=np.float64)
            )
            prediction_delta = (
                np.asarray(current[pred_key], dtype=np.float64)
                - np.asarray(previous[pred_key], dtype=np.float64)
            )
            residual_mm = (prediction_delta - gt_delta) * 1000.0
            result.append({
                **_metadata(current),
                "window_frames": window,
                "error_x_mm": float(residual_mm[0]),
                "error_y_mm": float(residual_mm[1]),
                "error_z_mm": float(residual_mm[2]),
                "rpe_mm": float(np.linalg.norm(residual_mm)),
            })
    return result


def _summary_by_window(rows: list[dict[str, Any]]) -> dict[str, Any]:
    return {
        str(window): _finite_summary([
            float(row["rpe_mm"]) for row in rows
            if int(row["window_frames"]) == window
        ], "mm")
        for window in WINDOW_FRAMES
    }


def _plot_whole_hand(
    path: Path, ate_rows: list[dict[str, Any]], rpe_rows: list[dict[str, Any]], fps: float,
) -> None:
    fig, axes = plt.subplots(2, 1, figsize=(14, 9))
    colors = {"left": "#00a6c8", "right": "#e09b00"}
    for side in SIDES:
        selected = [row for row in ate_rows if row["side"] == side]
        axes[0].plot(
            [int(row["sync_index"]) / fps for row in selected],
            [float(row["ate_mm"]) for row in selected],
            label=side, color=colors[side], linewidth=1.2,
        )
    axes[0].set_title("Whole-hand trajectory ATE after full-sequence median-bias removal")
    axes[0].set_ylabel("ATE (mm)")
    axes[0].grid(alpha=0.25)
    axes[0].legend()

    x = np.arange(1 + len(WINDOW_FRAMES))
    labels = ["ATE", "33ms", "100ms", "500ms", "1s"]
    for offset, side in zip((-0.18, 0.18), SIDES):
        side_ate = [float(row["ate_mm"]) for row in ate_rows if row["side"] == side]
        medians = [float(np.median(side_ate))]
        p95s = [float(np.percentile(side_ate, 95))]
        side_rpe = [row for row in rpe_rows if row["side"] == side]
        for window in WINDOW_FRAMES:
            values = [float(row["rpe_mm"]) for row in side_rpe if int(row["window_frames"]) == window]
            medians.append(float(np.median(values)))
            p95s.append(float(np.percentile(values, 95)))
        axes[1].bar(x + offset, medians, 0.34, color=colors[side], label=f"{side} median")
        axes[1].scatter(x + offset, p95s, color=colors[side], marker="_", s=220, linewidths=3, label=f"{side} P95")
    axes[1].set_xticks(x, labels)
    axes[1].set_ylabel("translation error (mm)")
    axes[1].set_title("Full-sequence ATE and sliding-window RPE")
    axes[1].grid(axis="y", alpha=0.25)
    axes[1].legend(ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def _plot_fingertip_heatmap(
    path: Path,
    global_ate: list[dict[str, Any]],
    local_ate: list[dict[str, Any]],
    global_rpe: list[dict[str, Any]],
    local_rpe: list[dict[str, Any]],
) -> None:
    columns = ["global ATE", "local ATE", "RPE 33ms", "RPE 100ms", "RPE 500ms", "RPE 1s"]
    fig, axes = plt.subplots(
        1, 2, figsize=(18, 6), sharey=True, constrained_layout=True
    )
    matrices = []
    for side in SIDES:
        matrix = np.zeros((len(TIP_NAMES), len(columns)), dtype=np.float64)
        for tip_index, tip in enumerate(TIP_NAMES):
            matrix[tip_index, 0] = np.median([
                float(row["ate_mm"]) for row in global_ate
                if row["side"] == side and row["fingertip"] == tip
            ])
            matrix[tip_index, 1] = np.median([
                float(row["ate_mm"]) for row in local_ate
                if row["side"] == side and row["fingertip"] == tip
            ])
            for column, window in enumerate(WINDOW_FRAMES, start=2):
                # Local RPE is the cleanest measure of articulation; use it as
                # the primary fingertip motion result in the heatmap.
                values = [
                    float(row["rpe_mm"]) for row in local_rpe
                    if row["side"] == side and row["fingertip"] == tip
                    and int(row["window_frames"]) == window
                ]
                matrix[tip_index, column] = np.median(values)
        matrices.append(matrix)
    vmax = max(float(np.nanpercentile(matrix, 95)) for matrix in matrices)
    for axis, side, matrix in zip(axes, SIDES, matrices):
        image = axis.imshow(matrix, cmap="YlOrRd", vmin=0.0, vmax=vmax, aspect="auto")
        axis.set_xticks(np.arange(len(columns)), columns, rotation=25, ha="right")
        axis.set_yticks(np.arange(len(TIP_NAMES)), TIP_NAMES)
        axis.set_title(f"{side.title()} fingertips (median mm)")
        for row_index in range(matrix.shape[0]):
            for column_index in range(matrix.shape[1]):
                axis.text(column_index, row_index, f"{matrix[row_index, column_index]:.1f}", ha="center", va="center", fontsize=9)
    fig.colorbar(image, ax=axes, label="median error (mm)", fraction=0.025, pad=0.035)
    fig.suptitle("Per-fingertip full-sequence ATE and local sliding-window RPE")
    fig.savefig(path, dpi=180)
    plt.close(fig)


def main() -> int:
    args = parse_args()
    session = args.session_dir.resolve()
    dataset = args.dataset.resolve()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    camera = json.loads((dataset / "calibration" / f"{args.camera}.json").read_text(encoding="utf-8"))
    calibration = json.loads(args.calibration_json.read_text(encoding="utf-8"))
    rows = read_csv(dataset / "multiview_frames.csv")
    timestamps = np.asarray([int(row[f"{args.camera}_timestamp_ns"]) for row in rows])
    sync_indices = [int(row["sync_index"]) for row in rows]
    sync = calibration["time"]["base_mapping"]
    target_s = (
        float(sync["a"]) * (timestamps - int(sync["ego_origin_timestamp_ns"])) * 1e-9
        + float(sync["b_s"])
        + float(calibration["time"].get("selected_correction_s", 0.0))
    )
    reference, reference_valid = _marker_reference_in_raw_imu(
        session, target_s, calibration, args.max_interpolation_gap_s
    )
    reference_pixels, reference_pixel_valid = _project_reference(
        reference, reference_valid, camera
    )
    fusion_rows = _load_fusion_rows(args.fusion)

    center_samples: dict[int, list[dict[str, Any]]] = {0: [], 1: []}
    tip_samples: dict[tuple[int, int], list[dict[str, Any]]] = {
        (side, joint): [] for side in range(2) for joint in TIP_INDICES
    }
    for frame, sync_index in enumerate(sync_indices):
        fused = _select_fusion_hands(
            fusion_rows.get(sync_index, {}), camera,
            reference_pixels[frame], reference_pixel_valid[frame],
            identity_mode="reported", max_hand_radius_m=args.max_fusion_hand_radius_m,
        )
        for side in range(2):
            prediction = fused.get(side)
            if prediction is None:
                continue
            use = (
                reference_valid[frame, side]
                & np.isfinite(reference[frame, side]).all(axis=1)
                & np.isfinite(prediction).all(axis=1)
            )
            if int(np.count_nonzero(use)) < args.minimum_common_joints:
                continue
            gt_center = np.mean(reference[frame, side, use], axis=0)
            wilor_center = np.mean(prediction[use], axis=0)
            common = {
                "sync_index": sync_index,
                "timestamp_ns": int(timestamps[frame]),
                "side": SIDES[side],
            }
            center_samples[side].append({
                **common, "gt": gt_center, "prediction": wilor_center,
            })
            for joint, tip_name in zip(TIP_INDICES, TIP_NAMES):
                if not use[joint]:
                    continue
                tip_samples[(side, joint)].append({
                    **common,
                    "fingertip": tip_name,
                    "gt": reference[frame, side, joint],
                    "prediction": prediction[joint],
                    "gt_local": reference[frame, side, joint] - gt_center,
                    "prediction_local": prediction[joint] - wilor_center,
                })

    center_ate: list[dict[str, Any]] = []
    center_rpe: list[dict[str, Any]] = []
    center_biases: dict[str, list[float]] = {}
    for side in range(2):
        samples = center_samples[side]
        bias = _robust_bias(samples, "gt", "prediction")
        center_biases[SIDES[side]] = (bias * 1000.0).tolist()
        center_ate.extend(_ate_rows(samples, "gt", "prediction", bias))
        center_rpe.extend(_rpe_rows(samples, "gt", "prediction"))

    tip_global_ate: list[dict[str, Any]] = []
    tip_local_ate: list[dict[str, Any]] = []
    tip_global_rpe: list[dict[str, Any]] = []
    tip_local_rpe: list[dict[str, Any]] = []
    tip_biases: dict[str, dict[str, Any]] = {side: {} for side in SIDES}
    for side in range(2):
        for joint, tip_name in zip(TIP_INDICES, TIP_NAMES):
            samples = tip_samples[(side, joint)]
            global_bias = _robust_bias(samples, "gt", "prediction")
            local_bias = _robust_bias(samples, "gt_local", "prediction_local")
            tip_biases[SIDES[side]][tip_name] = {
                "global_xyz_mm": (global_bias * 1000.0).tolist(),
                "local_xyz_mm": (local_bias * 1000.0).tolist(),
            }
            tip_global_ate.extend(_ate_rows(samples, "gt", "prediction", global_bias))
            tip_local_ate.extend(_ate_rows(samples, "gt_local", "prediction_local", local_bias))
            tip_global_rpe.extend(_rpe_rows(samples, "gt", "prediction"))
            tip_local_rpe.extend(_rpe_rows(samples, "gt_local", "prediction_local"))

    ate_fields = [
        "sync_index", "timestamp_ns", "side", "fingertip",
        "bias_x_mm", "bias_y_mm", "bias_z_mm",
        "error_x_mm", "error_y_mm", "error_z_mm", "ate_mm",
    ]
    center_ate_fields = [field for field in ate_fields if field != "fingertip"]
    rpe_fields = [
        "sync_index", "timestamp_ns", "side", "fingertip", "window_frames",
        "error_x_mm", "error_y_mm", "error_z_mm", "rpe_mm",
    ]
    center_rpe_fields = [field for field in rpe_fields if field != "fingertip"]
    _write_csv(output / "whole_hand_ate.csv", center_ate, center_ate_fields)
    _write_csv(output / "whole_hand_rpe.csv", center_rpe, center_rpe_fields)
    _write_csv(output / "fingertip_global_ate.csv", tip_global_ate, ate_fields)
    _write_csv(output / "fingertip_local_ate.csv", tip_local_ate, ate_fields)
    _write_csv(output / "fingertip_global_rpe.csv", tip_global_rpe, rpe_fields)
    _write_csv(output / "fingertip_local_rpe.csv", tip_local_rpe, rpe_fields)

    fps = 30.0
    _plot_whole_hand(output / "whole_hand_sequence_error.png", center_ate, center_rpe, fps)
    _plot_fingertip_heatmap(
        output / "fingertip_sequence_error_heatmap.png",
        tip_global_ate, tip_local_ate, tip_global_rpe, tip_local_rpe,
    )

    per_tip: dict[str, Any] = {side: {} for side in SIDES}
    for side in SIDES:
        for tip in TIP_NAMES:
            global_ate_rows = [row for row in tip_global_ate if row["side"] == side and row["fingertip"] == tip]
            local_ate_rows = [row for row in tip_local_ate if row["side"] == side and row["fingertip"] == tip]
            global_rpe_rows = [row for row in tip_global_rpe if row["side"] == side and row["fingertip"] == tip]
            local_rpe_rows = [row for row in tip_local_rpe if row["side"] == side and row["fingertip"] == tip]
            per_tip[side][tip] = {
                "global_bias_aligned_ate": _finite_summary([float(row["ate_mm"]) for row in global_ate_rows], "mm"),
                "local_bias_aligned_ate": _finite_summary([float(row["ate_mm"]) for row in local_ate_rows], "mm"),
                "global_rpe_by_window_frames": _summary_by_window(global_rpe_rows),
                "local_rpe_by_window_frames": _summary_by_window(local_rpe_rows),
            }
    report = {
        "schema": "wilor_nokov_full_sequence_metrics_v1",
        "status": "ok",
        "primary_method": {
            "ate": "For each hand/fingertip track, estimate one coordinate-wise median WiLoR-minus-GT bias from all valid frames, subtract it, then aggregate residuals over the complete sequence.",
            "rpe": "Compare WiLoR and GT displacement vectors over every valid sliding pair at 1, 3, 15, and 30 frames; no single t0 is used.",
            "local_fingertip": "Express each fingertip relative to its own system's hand centroid before ATE/RPE to remove whole-hand translation.",
            "window_frames": list(WINDOW_FRAMES),
            "window_seconds_at_30fps": [window / fps for window in WINDOW_FRAMES],
        },
        "inputs": {
            "frame_count": len(rows), "fusion": str(args.fusion.resolve()),
            "camera": args.camera, "minimum_common_joints": args.minimum_common_joints,
        },
        "metrics": {
            "whole_hand": {
                "bias_xyz_mm": center_biases,
                "ate_all": _finite_summary([float(row["ate_mm"]) for row in center_ate], "mm"),
                "ate_by_side": {
                    side: _finite_summary([
                        float(row["ate_mm"]) for row in center_ate if row["side"] == side
                    ], "mm") for side in SIDES
                },
                "rpe_all_by_window_frames": _summary_by_window(center_rpe),
                "rpe_by_side_and_window_frames": {
                    side: _summary_by_window([row for row in center_rpe if row["side"] == side])
                    for side in SIDES
                },
            },
            "fingertips": {
                "bias_xyz_mm": tip_biases,
                "global_ate_all": _finite_summary([float(row["ate_mm"]) for row in tip_global_ate], "mm"),
                "local_ate_all": _finite_summary([float(row["ate_mm"]) for row in tip_local_ate], "mm"),
                "global_rpe_all_by_window_frames": _summary_by_window(tip_global_rpe),
                "local_rpe_all_by_window_frames": _summary_by_window(tip_local_rpe),
                "per_side_and_finger": per_tip,
            },
        },
        "files": {
            "whole_hand_plot": "whole_hand_sequence_error.png",
            "fingertip_heatmap": "fingertip_sequence_error_heatmap.png",
            "whole_hand_ate_csv": "whole_hand_ate.csv",
            "whole_hand_rpe_csv": "whole_hand_rpe.csv",
            "fingertip_global_ate_csv": "fingertip_global_ate.csv",
            "fingertip_local_ate_csv": "fingertip_local_ate.csv",
            "fingertip_global_rpe_csv": "fingertip_global_rpe.csv",
            "fingertip_local_rpe_csv": "fingertip_local_rpe.csv",
        },
        "limitation": "NOKOV balls remain physical proxies rather than exact anatomical joints; full-sequence bias removal reduces constant placement bias but cannot remove pose-dependent marker-to-joint differences.",
    }
    report_path = output / "sequence_metrics.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "status": "ok",
        "whole_hand": report["metrics"]["whole_hand"],
        "fingertips": {
            key: value for key, value in report["metrics"]["fingertips"].items()
            if key != "per_side_and_finger" and key != "bias_xyz_mm"
        },
        "report": str(report_path),
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
