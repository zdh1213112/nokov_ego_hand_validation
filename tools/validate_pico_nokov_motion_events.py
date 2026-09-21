#!/usr/bin/env python3
"""Validate an existing Tracker-rotation time map with held-out motion boundaries."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sync-json", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--minimum-motion-s", type=float, default=0.25)
    parser.add_argument("--minimum-static-s", type=float, default=0.50)
    parser.add_argument("--maximum-match-ms", type=float, default=300.0)
    parser.add_argument("--minimum-matched-events-per-side", type=int, default=4)
    parser.add_argument("--no-plot", action="store_true")
    return parser.parse_args()


def interval_mask(time_s: np.ndarray, intervals: list[tuple[float, float]]) -> np.ndarray:
    mask = np.zeros(len(time_s), dtype=bool)
    for start, end in intervals:
        mask |= (time_s >= start) & (time_s < end)
    return mask


def speed_thresholds(values: np.ndarray) -> dict[str, float]:
    values = np.asarray(values, dtype=np.float64)
    values = values[np.isfinite(values)]
    if len(values) < 100:
        raise RuntimeError("fewer than 100 training speed samples for event thresholds")
    q10, q30, q90 = np.percentile(values, [10.0, 30.0, 90.0])
    low = values[values <= q30]
    floor = float(np.median(low))
    mad_sigma = float(1.4826 * np.median(np.abs(low - floor)))
    dynamic = max(float(q90 - floor), 1e-6)
    off = floor + max(3.0 * mad_sigma, 0.15 * dynamic, 0.02)
    on = floor + max(6.0 * mad_sigma, 0.35 * dynamic, 0.05)
    if off >= on:
        off = floor + 0.5 * (on - floor)
    return {
        "floor_rad_s": floor,
        "mad_sigma_rad_s": mad_sigma,
        "off_rad_s": float(off),
        "on_rad_s": float(on),
        "q10_rad_s": float(q10),
        "q90_rad_s": float(q90),
    }


def _sustained_end(
    time_s: np.ndarray,
    condition: np.ndarray,
    valid: np.ndarray,
    start: int,
    duration_s: float,
) -> int | None:
    if not valid[start] or not condition[start]:
        return None
    index = start
    while index + 1 < len(time_s) and valid[index + 1] and condition[index + 1]:
        index += 1
        if time_s[index] - time_s[start] >= duration_s:
            return index
    return index if time_s[index] - time_s[start] >= duration_s else None


def detect_events(
    time_s: np.ndarray,
    speed: np.ndarray,
    valid: np.ndarray,
    on_threshold: float,
    off_threshold: float,
    minimum_motion_s: float,
    minimum_static_s: float,
) -> tuple[list[dict[str, Any]], np.ndarray]:
    """Hysteresis state machine; event time is the first sample of a sustained run."""
    state = -np.ones(len(time_s), dtype=np.int8)
    events: list[dict[str, Any]] = []
    current: int | None = None
    index = 0
    while index < len(time_s):
        if not valid[index] or not math.isfinite(float(speed[index])):
            current = None
            index += 1
            continue
        if current is None:
            low_end = _sustained_end(
                time_s, speed <= off_threshold, valid, index, minimum_static_s
            )
            high_end = _sustained_end(
                time_s, speed >= on_threshold, valid, index, minimum_motion_s
            )
            if low_end is not None:
                current = 0
                state[index:low_end + 1] = 0
                index = low_end + 1
                continue
            if high_end is not None:
                current = 1
                state[index:high_end + 1] = 1
                index = high_end + 1
                continue
            index += 1
            continue
        state[index] = current
        if current == 0 and speed[index] >= on_threshold:
            end = _sustained_end(
                time_s, speed >= on_threshold, valid, index, minimum_motion_s
            )
            if end is not None:
                events.append({"type": "start", "time_s": float(time_s[index])})
                current = 1
                state[index:end + 1] = 1
                index = end + 1
                continue
        elif current == 1 and speed[index] <= off_threshold:
            end = _sustained_end(
                time_s, speed <= off_threshold, valid, index, minimum_static_s
            )
            if end is not None:
                events.append({"type": "stop", "time_s": float(time_s[index])})
                current = 0
                state[index:end + 1] = 0
                index = end + 1
                continue
        index += 1
    return events, state


def in_intervals(value: float, intervals: list[tuple[float, float]]) -> bool:
    return any(start <= value < end for start, end in intervals)


def match_events(
    pico: list[dict[str, Any]],
    nokov: list[dict[str, Any]],
    intervals: list[tuple[float, float]],
    maximum_match_s: float,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    pico = [event for event in pico if in_intervals(event["time_s"], intervals)]
    nokov = [event for event in nokov if in_intervals(event["time_s"], intervals)]
    unused = set(range(len(nokov)))
    matched: list[dict[str, Any]] = []
    unmatched_pico: list[dict[str, Any]] = []
    for event in pico:
        candidates = [
            index for index in unused
            if nokov[index]["type"] == event["type"]
            and abs(nokov[index]["time_s"] - event["time_s"]) <= maximum_match_s
        ]
        if not candidates:
            unmatched_pico.append(event)
            continue
        index = min(candidates, key=lambda item: abs(nokov[item]["time_s"] - event["time_s"]))
        unused.remove(index)
        residual_ms = (nokov[index]["time_s"] - event["time_s"]) * 1000.0
        matched.append({
            "type": event["type"],
            "pico_time_s": event["time_s"],
            "nokov_time_on_pico_axis_s": nokov[index]["time_s"],
            "residual_ms": float(residual_ms),
        })
    return matched, unmatched_pico, [nokov[index] for index in sorted(unused)]


def residual_summary(matched: list[dict[str, Any]]) -> dict[str, float | int | None]:
    if not matched:
        return {
            "count": 0, "mean_signed_ms": None, "median_absolute_ms": None,
            "p95_absolute_ms": None, "max_absolute_ms": None,
            "residual_trend_ms_per_s": None,
        }
    time_s = np.asarray([row["pico_time_s"] for row in matched])
    residual = np.asarray([row["residual_ms"] for row in matched])
    absolute = np.abs(residual)
    trend = None
    if len(matched) >= 3 and np.ptp(time_s) > 1e-9:
        trend = float(np.polyfit(time_s, residual, 1)[0])
    return {
        "count": len(matched),
        "mean_signed_ms": float(np.mean(residual)),
        "median_absolute_ms": float(np.median(absolute)),
        "p95_absolute_ms": float(np.percentile(absolute, 95)),
        "max_absolute_ms": float(np.max(absolute)),
        "residual_trend_ms_per_s": trend,
    }


def state_metrics(
    pico_state: np.ndarray,
    nokov_state: np.ndarray,
    support: np.ndarray,
    rate_hz: float,
) -> dict[str, float | int | None]:
    valid = support & (pico_state >= 0) & (nokov_state >= 0)
    if not np.any(valid):
        return {
            "sample_count": 0, "pico_motion_fraction": None,
            "nokov_motion_fraction": None, "state_agreement": None,
            "motion_iou": None, "static_iou": None, "mismatch_duration_s": None,
        }
    pico = pico_state[valid] == 1
    nokov = nokov_state[valid] == 1
    motion_union = pico | nokov
    static_union = (~pico) | (~nokov)
    return {
        "sample_count": int(np.count_nonzero(valid)),
        "pico_motion_fraction": float(np.mean(pico)),
        "nokov_motion_fraction": float(np.mean(nokov)),
        "state_agreement": float(np.mean(pico == nokov)),
        "motion_iou": (
            float(np.count_nonzero(pico & nokov) / np.count_nonzero(motion_union))
            if np.any(motion_union) else None
        ),
        "static_iou": (
            float(np.count_nonzero((~pico) & (~nokov)) / np.count_nonzero(static_union))
            if np.any(static_union) else None
        ),
        "mismatch_duration_s": float(np.count_nonzero(pico != nokov) / rate_hz),
    }


def load_signal(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    rows = list(csv.DictReader(path.open("r", encoding="utf-8-sig", newline="")))
    if not rows:
        raise RuntimeError(f"no rows in {path}")
    time_s = np.asarray([float(row["pico_relative_s"]) for row in rows])
    pico = np.asarray([float(row["pico_speed"]) if row["pico_speed"] else np.nan for row in rows])
    nokov = np.asarray([float(row["nokov_new_speed"]) if row["nokov_new_speed"] else np.nan for row in rows])
    common = np.asarray([row["common_support"] == "1" for row in rows])
    return time_s, pico, nokov, common


def write_csv(path: Path, results: dict[str, dict[str, Any]]) -> None:
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=(
            "side", "event_type", "pico_time_s", "nokov_time_on_pico_axis_s", "residual_ms"
        ))
        writer.writeheader()
        for side, result in results.items():
            for row in result["matched_events"]:
                writer.writerow({"side": side, "event_type": row["type"], **{
                    key: f"{row[key]:.6f}" for key in (
                        "pico_time_s", "nokov_time_on_pico_axis_s", "residual_ms"
                    )
                }})


def write_report(path: Path, report: dict[str, Any]) -> None:
    lines = [
        "# PICO—NOKOV 运动开始/停止事件对齐诊断", "",
        f"状态：`{report['status']}`。本工具只使用同步拟合未见过的奇数 8 秒验证块。", "",
        "该结果验证端到端运动状态边界的一致性，包含时钟残差、设备滤波、采样量化和阈值检测误差；",
        "没有共同硬件触发时，不能把它解释成硬件时钟真值。", "",
        "| 侧 | 匹配事件 | PICO未匹配 | NOKOV未匹配 | 中位绝对残差(ms) | P95绝对残差(ms) | 状态一致率 | 运动IoU |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for side, result in report["sides"].items():
        summary, state = result["event_residual"], result["state_metrics"]
        value = lambda item, digits=3: "—" if item is None else f"{item:.{digits}f}"
        state_agreement = (
            state["state_agreement"] if result["metrics_valid_for_sync_judgement"] else None
        )
        motion_iou = (
            state["motion_iou"] if result["metrics_valid_for_sync_judgement"] else None
        )
        lines.append(
            f"| {side} | {summary['count']} | {len(result['unmatched_pico_events'])} | "
            f"{len(result['unmatched_nokov_events'])} | {value(summary['median_absolute_ms'])} | "
            f"{value(summary['p95_absolute_ms'])} | {value(state_agreement)} | "
            f"{value(motion_iou)} |"
        )
    lines.extend(["", "## 判定", ""])
    lines.extend(f"- {reason}" for reason in report["review_reasons"])
    lines.extend([
        "", "本工具当前是候选诊断项，不参与默认同步硬门槛。只有在专门录制多次明确停顿/启动的",
        "新数据上验证阈值稳定性后，才应确定正式验收阈值。", "",
    ])
    path.write_text("\n".join(lines), encoding="utf-8")


def save_plot(path: Path, datasets: dict[str, dict[str, Any]]) -> None:
    import matplotlib.pyplot as plt

    plt.switch_backend("Agg")
    figure, axes = plt.subplots(len(datasets), 1, figsize=(14, 4.2 * len(datasets)), squeeze=False)
    for axis, (side, data) in zip(axes[:, 0], datasets.items()):
        axis.plot(data["time_s"], data["pico_speed"], label="PICO", linewidth=1.3)
        axis.plot(data["time_s"], data["nokov_speed"], label="NOKOV aligned", linewidth=1.3)
        for start, end in data["validation_intervals"]:
            axis.axvspan(start, end, color="0.8", alpha=0.25)
        for row in data["matched_events"]:
            color = "#2ca02c" if row["type"] == "start" else "#d62728"
            axis.axvline(row["pico_time_s"], color=color, linestyle="--", alpha=0.7)
            axis.axvline(row["nokov_time_on_pico_axis_s"], color=color, linestyle=":", alpha=0.7)
        axis.axhline(data["pico_thresholds"]["on_rad_s"], color="#1f77b4", linestyle="--", alpha=0.35)
        axis.axhline(data["nokov_thresholds"]["on_rad_s"], color="#ff7f0e", linestyle="--", alpha=0.35)
        axis.set_title(f"{side}: held-out motion-boundary validation")
        axis.set_xlabel("PICO relative time (s)")
        axis.set_ylabel("angular speed (rad/s)")
        axis.grid(alpha=0.25)
        axis.legend()
    figure.tight_layout()
    figure.savefig(path, dpi=150)
    plt.close(figure)


def main() -> int:
    args = parse_args()
    if min(args.minimum_motion_s, args.minimum_static_s, args.maximum_match_ms) <= 0:
        print("[FAIL] durations and match limit must be positive", file=sys.stderr)
        return 2
    if args.minimum_matched_events_per_side < 1:
        print("[FAIL] minimum matched events must be positive", file=sys.stderr)
        return 2
    try:
        sync_path = args.sync_json.resolve()
        sync = json.loads(sync_path.read_text(encoding="utf-8-sig"))
        if sync.get("signal", {}).get("synchronization_strategy") != (
            "host_prior_masked_rotation_even_blocks_fit_odd_blocks_validate"
        ):
            raise RuntimeError("sync JSON is not a Tracker-rotation blocked-validation report")
        output = (args.output_dir or sync_path.parent / "motion_event_validation").resolve()
        output.mkdir(parents=True, exist_ok=True)
        pairs = sync["signal"]["pairs"]
        results: dict[str, dict[str, Any]] = {}
        review_reasons: list[str] = []
        plot_data: dict[str, dict[str, Any]] = {}
        all_rows: list[dict[str, Any]] = []
        for side, _serial, _rigid in pairs:
            signal_path = sync_path.parent / f"{side}_aligned_signals.csv"
            time_s, pico_speed, nokov_speed, common = load_signal(signal_path)
            rate_hz = 1.0 / float(np.median(np.diff(time_s)))
            guard = float(sync["protocol"]["block_edge_guard_s"])
            side_blocks = [block for block in sync["blocks"] if block["side"] == side]
            train_intervals = [
                (float(block["start_s"]) + guard, float(block["end_s"]) - guard)
                for block in side_blocks if block["fold"] == "train"
            ]
            validation_intervals = [
                (float(block["start_s"]) + guard, float(block["end_s"]) - guard)
                for block in side_blocks if block["fold"] == "validation"
            ]
            train = common & interval_mask(time_s, train_intervals)
            validation = common & interval_mask(time_s, validation_intervals)
            pico_thresholds = speed_thresholds(pico_speed[train])
            nokov_thresholds = speed_thresholds(nokov_speed[train])
            pico_events, pico_state = detect_events(
                time_s, pico_speed, common, pico_thresholds["on_rad_s"],
                pico_thresholds["off_rad_s"], args.minimum_motion_s,
                args.minimum_static_s,
            )
            nokov_events, nokov_state = detect_events(
                time_s, nokov_speed, common, nokov_thresholds["on_rad_s"],
                nokov_thresholds["off_rad_s"], args.minimum_motion_s,
                args.minimum_static_s,
            )
            matched, unmatched_pico, unmatched_nokov = match_events(
                pico_events, nokov_events, validation_intervals,
                args.maximum_match_ms * 1e-3,
            )
            summary = residual_summary(matched)
            states = state_metrics(pico_state, nokov_state, validation, rate_hz)
            if summary["count"] < args.minimum_matched_events_per_side:
                review_reasons.append(
                    f"{side}: only {summary['count']} matched held-out boundaries; "
                    f"need at least {args.minimum_matched_events_per_side}"
                )
            if not validation_intervals:
                review_reasons.append(f"{side}: no informative held-out validation block")
            result = {
                "validation_intervals_s": validation_intervals,
                "training_threshold_source_intervals_s": train_intervals,
                "pico_thresholds": pico_thresholds,
                "nokov_thresholds": nokov_thresholds,
                "matched_events": matched,
                "unmatched_pico_events": unmatched_pico,
                "unmatched_nokov_events": unmatched_nokov,
                "event_residual": summary,
                "state_metrics": states,
                "metrics_valid_for_sync_judgement": bool(
                    summary["count"] >= args.minimum_matched_events_per_side
                ),
            }
            results[side] = result
            all_rows.extend({"side": side, **row} for row in matched)
            plot_data[side] = {
                "time_s": time_s, "pico_speed": pico_speed, "nokov_speed": nokov_speed,
                "validation_intervals": validation_intervals, "matched_events": matched,
                "pico_thresholds": pico_thresholds, "nokov_thresholds": nokov_thresholds,
            }
        report = {
            "schema": "pico_nokov_motion_event_alignment_v1",
            "status": "sufficient_events" if not review_reasons else "insufficient_events",
            "role": "candidate diagnostic; not a default hard acceptance gate",
            "sync_json": str(sync_path),
            "sync_status": sync.get("status"),
            "definition": {
                "validation_data": "odd 8-second held-out blocks only",
                "threshold_calibration": "per-system robust thresholds from even training blocks",
                "event_residual": "NOKOV boundary on mapped PICO time axis minus PICO boundary",
                "minimum_motion_s": args.minimum_motion_s,
                "minimum_static_s": args.minimum_static_s,
                "maximum_match_ms": args.maximum_match_ms,
            },
            "sides": results,
            "review_reasons": review_reasons or [
                "event count is sufficient for method evaluation; acceptance thresholds are not yet validated"
            ],
            "files": {
                "events": "motion_event_alignment.csv",
                "plot": None if args.no_plot else "motion_event_alignment.png",
                "chinese_report": "motion_event_alignment_report_zh.md",
            },
        }
        (output / "motion_event_alignment.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        write_csv(output / "motion_event_alignment.csv", results)
        write_report(output / "motion_event_alignment_report_zh.md", report)
        if not args.no_plot:
            save_plot(output / "motion_event_alignment.png", plot_data)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] motion-event validation failed: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Motion-event validation: {output / 'motion_event_alignment.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
