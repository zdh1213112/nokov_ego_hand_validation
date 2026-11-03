#!/usr/bin/env python3
"""Time-align daily PICO/NOKOV captures and audit suspected Tracker jumps.

The reported errors compare displacement *magnitudes* over matching time
windows. They are coordinate-free diagnostics, not calibrated 3-D pose errors.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np


PAIRS = {
    "left": "pico_tracker_left",
    "right": "pico_tracker_right",
}


def load(path: Path, *, source: str, identity: str) -> tuple[np.ndarray, np.ndarray, dict]:
    time_key = "host_receive_perf_ns" if source == "pico" else "receive_perf_ns"
    name_key = "tracker_side" if source == "pico" else "rigid_body_name"
    pos_keys = ("x_m", "y_m", "z_m") if source == "pico" else ("x_mm", "y_mm", "z_mm")
    scale = 1000.0 if source == "pico" else 1.0
    times, positions = [], []
    counts = {"rows": 0, "invalid": 0, "stale": 0, "duplicate": 0}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            if row[name_key] != identity:
                continue
            counts["rows"] += 1
            counts["stale"] += row.get("stale") == "1"
            counts["duplicate"] += row.get("duplicate") == "1"
            if row["valid_numeric"] != "1" or row.get("stale") == "1" or row.get("duplicate") == "1":
                counts["invalid"] += 1
                continue
            xyz = np.array([float(row[k]) for k in pos_keys]) * scale
            if not np.isfinite(xyz).all():
                counts["invalid"] += 1
                continue
            times.append(int(row[time_key]))
            positions.append(xyz)
    t = np.asarray(times, dtype=np.int64)
    p = np.asarray(positions, dtype=float).reshape(-1, 3)
    if len(t):
        order = np.argsort(t, kind="stable")
        t, p = t[order], p[order]
        keep = np.r_[True, np.diff(t) > 0]
        t, p = t[keep], p[keep]
    return t, p, counts


def positions_at(t: np.ndarray, p: np.ndarray, query: np.ndarray) -> np.ndarray:
    return np.column_stack([np.interp(query, t, p[:, axis]) for axis in range(3)])


def bracket_ok(t: np.ndarray, query: np.ndarray, max_gap: float = .05) -> np.ndarray:
    right = np.searchsorted(t, query, side="left")
    inside = (right > 0) & (right < len(t))
    r = np.clip(right, 1, len(t) - 1)
    return inside & ((t[r] - t[r - 1]) <= max_gap)


def window_displacement(t: np.ndarray, p: np.ndarray, start: np.ndarray, width: float) -> np.ndarray:
    return np.linalg.norm(positions_at(t, p, start + width) - positions_at(t, p, start), axis=1)


def fit_lag(pt: np.ndarray, pp: np.ndarray, nt: np.ndarray, np_: np.ndarray) -> dict:
    """Refine one host-clock lag from coordinate-free 250 ms motion envelopes."""
    width = .25
    grid = np.arange(max(pt[0], nt[0] + .15) + .15, min(pt[-1], nt[-1] - .15) - width - .15, .05)
    if len(grid) < 100:
        return {"lag_s": 0.0, "correlation": None, "status": "insufficient_overlap"}
    pd = window_displacement(pt, pp, grid, width)
    pd = np.minimum(pd, np.percentile(pd, 98))
    if np.std(pd) < .5:
        return {"lag_s": 0.0, "correlation": None, "status": "insufficient_motion"}
    candidates = np.arange(-.15, .1501, .005)
    scores = []
    for lag in candidates:
        nd = window_displacement(nt, np_, grid + lag, width)
        nd = np.minimum(nd, np.percentile(nd, 98))
        scores.append(float(np.corrcoef(pd, nd)[0, 1]) if np.std(nd) >= .5 else -1.0)
    best = int(np.argmax(scores))
    score = scores[best]
    competing = np.abs(candidates - candidates[best]) >= .05
    margin = float(score - np.max(np.asarray(scores)[competing]))
    # Slow, smooth motions give a broad peak. Do not report a millisecond lag
    # merely because one candidate is the numerical maximum.
    identified = score >= .7 and margin >= .03 and best not in (0, len(candidates) - 1)
    lag = float(candidates[best]) if identified else 0.0
    return {
        "lag_s": lag,
        "best_candidate_lag_s": float(candidates[best]),
        "correlation": score,
        "peak_margin_outside_50ms": margin,
        "status": "motion_refined" if identified else "host_clock_only",
    }


def find_jumps(pt: np.ndarray, pp: np.ndarray, nt: np.ndarray, np_: np.ndarray, lag: float) -> list[dict]:
    step = np.linalg.norm(np.diff(pp, axis=0), axis=1)
    jumps = []
    for i in np.flatnonzero(step >= 10.0):
        before = pt[i] + lag - .05
        after = pt[i + 1] + lag + .05
        if before < nt[0] or after > nt[-1]:
            continue
        nokov_motion = float(window_displacement(nt, np_, np.array([before]), after - before)[0])
        if nokov_motion < 3.0 and nokov_motion < .25 * step[i]:
            jumps.append({
                "time_s": float(pt[i]),
                "pico_step_mm": float(step[i]),
                "nokov_around_step_mm": nokov_motion,
                "pico_dt_ms": float((pt[i + 1] - pt[i]) * 1000),
            })
    return jumps


def summary(x: np.ndarray) -> dict | None:
    if not len(x):
        return None
    return {"count": int(len(x)), "mean_mm": float(np.mean(x)), "median_mm": float(np.median(x)),
            "p95_mm": float(np.percentile(x, 95)), "max_mm": float(np.max(x))}


def endpoint_comparison(pt: np.ndarray, pp: np.ndarray, nt: np.ndarray, np_: np.ndarray, lag: float) -> tuple[float, float, float]:
    start = max(pt[0], nt[0] - lag)
    end = min(pt[-1], nt[-1] - lag)
    p0 = np.median(pp[(pt >= start) & (pt <= start + .5)], axis=0)
    p1 = np.median(pp[(pt >= end - .5) & (pt <= end)], axis=0)
    n0 = np.median(np_[(nt >= start + lag) & (nt <= start + lag + .5)], axis=0)
    n1 = np.median(np_[(nt >= end + lag - .5) & (nt <= end + lag)], axis=0)
    pico = float(np.linalg.norm(p1 - p0))
    nokov = float(np.linalg.norm(n1 - n0))
    return pico, nokov, abs(pico - nokov)


def analyze_pair(session: Path, side: str, origin_ns: int) -> tuple[dict, list[dict]]:
    p_ns, pp, pc = load(session / "pico/pico_tracker_poses.csv", source="pico", identity=side)
    n_ns, np_, nc = load(session / "nokov/nokov_rigid_bodies.csv", source="nokov", identity=PAIRS[side])
    if len(p_ns) < 10 or len(n_ns) < 10:
        return {"side": side, "status": "missing_stream", "pico": pc, "nokov": nc}, []
    pt = (p_ns - origin_ns).astype(float) * 1e-9
    nt = (n_ns - origin_ns).astype(float) * 1e-9
    clock = fit_lag(pt, pp, nt, np_)
    lag = clock["lag_s"]
    jumps = find_jumps(pt, pp, nt, np_, lag)
    grid_start = max(pt[0], nt[0] - lag) + .05
    grid_end = min(pt[-1], nt[-1] - lag) - 1.05
    grid = np.arange(grid_start, grid_end, .25)
    p_gap = np.r_[np.nan, np.diff(pt)]
    n_gap = np.r_[np.nan, np.diff(nt)]
    valid = (bracket_ok(pt, grid) & bracket_ok(pt, grid + 1)
             & bracket_ok(nt, grid + lag) & bracket_ok(nt, grid + lag + 1))
    # A window cannot bridge any raw sampling outage over 50 ms.
    for i, start in enumerate(grid):
        if np.any((pt >= start) & (pt <= start + 1) & (p_gap > .05)):
            valid[i] = False
        if np.any((nt >= start + lag) & (nt <= start + lag + 1) & (n_gap > .05)):
            valid[i] = False
    grid = grid[valid]
    if not len(grid):
        return {"side": side, "status": "no_aligned_windows", "clock": clock, "jumps": jumps}, []
    pd = window_displacement(pt, pp, grid, 1.0)
    nd = window_displacement(nt, np_, grid + lag, 1.0)
    err = np.abs(pd - nd)
    # Compare motion windows separately from stationary windows; the latter can
    # make a failed tracking session look deceptively accurate.
    moving = nd >= 5.0
    frozen = (nd >= 10.0) & (pd < 2.0)
    jump_affected = np.zeros(len(grid), dtype=bool)
    for jump in jumps:
        # Include a 250 ms guard on each side of a discontinuity.
        jump_affected |= (grid <= jump["time_s"] + .25) & (grid + 1 >= jump["time_s"] - .25)
    clean = moving & ~frozen & ~jump_affected
    rows = [{"session": session.name[-3:], "side": side, "start_s": float(start),
             "end_s": float(start + 1), "pico_mm": float(pdv), "nokov_mm": float(ndv),
             "abs_error_mm": float(e), "moving": bool(mv), "frozen": bool(fr),
             "jump_affected": bool(ja), "clean": bool(ok)}
            for start, pdv, ndv, e, mv, fr, ja, ok in zip(grid, pd, nd, err, moving, frozen, jump_affected, clean, strict=True)]
    # Endpoint diagnostic uses exactly the same host-clock interval after lag.
    common_start = max(pt[0], nt[0] - lag)
    common_end = min(pt[-1], nt[-1] - lag)
    p_net, n_net, endpoint_error = endpoint_comparison(pt, pp, nt, np_, lag)
    sensitivity = [endpoint_comparison(pt, pp, nt, np_, float(test_lag))[2]
                   for test_lag in np.arange(-.15, .151, .025)]
    result = {
        "side": side, "status": "ok", "pico": pc, "nokov": nc, "clock": clock,
        "common_interval_s": float(common_end - common_start),
        "pico_max_gap_ms": float(np.max(np.diff(pt)) * 1000),
        "nokov_max_gap_ms": float(np.max(np.diff(nt)) * 1000),
        "jump_count": len(jumps), "jumps": jumps,
        "endpoint_pico_mm": p_net, "endpoint_nokov_mm": n_net,
        "endpoint_abs_error_mm": endpoint_error,
        "endpoint_error_lag_plusminus_150ms_range_mm": [min(sensitivity), max(sensitivity)],
        "raw_moving_1s_error": summary(err[moving]), "clean_moving_1s_error": summary(err[clean]),
        "all_1s_error": summary(err),
        "moving_windows": int(np.count_nonzero(moving)),
        "jump_affected_moving_windows": int(np.count_nonzero(moving & jump_affected)),
        "frozen_moving_windows": int(np.count_nonzero(moving & frozen)),
        "clean_moving_windows": int(np.count_nonzero(clean)),
        "clean_moving_fraction": float(np.count_nonzero(clean) / max(1, np.count_nonzero(moving))),
    }
    return result, rows


def report_outputs(output: Path, results: list[dict], rows: list[dict]) -> None:
    summary_fields = [
        "session", "side", "status", "clock_lag_ms", "clock_correlation", "overlap_s",
        "endpoint_pico_mm", "endpoint_nokov_mm", "endpoint_abs_error_mm",
        "suspected_jump_steps", "max_suspected_jump_mm", "frozen_moving_windows",
        "moving_windows", "clean_moving_windows", "raw_moving_1s_mae_mm",
        "clean_moving_1s_mae_mm", "clean_moving_1s_p95_mm",
    ]
    records = []
    for session in results:
        for side, pair in session["pairs"].items():
            record = {"session": session["session"][-3:], "side": side, "status": pair["status"]}
            if pair["status"] == "ok":
                raw, clean = pair["raw_moving_1s_error"], pair["clean_moving_1s_error"]
                record.update({
                    "clock_lag_ms": pair["clock"]["lag_s"] * 1000,
                    "clock_correlation": pair["clock"]["correlation"],
                    "overlap_s": pair["common_interval_s"],
                    "endpoint_pico_mm": pair["endpoint_pico_mm"],
                    "endpoint_nokov_mm": pair["endpoint_nokov_mm"],
                    "endpoint_abs_error_mm": pair["endpoint_abs_error_mm"],
                    "suspected_jump_steps": pair["jump_count"],
                    "max_suspected_jump_mm": max((j["pico_step_mm"] for j in pair["jumps"]), default=0),
                    "frozen_moving_windows": pair["frozen_moving_windows"],
                    "moving_windows": pair["moving_windows"],
                    "clean_moving_windows": pair["clean_moving_windows"],
                    "raw_moving_1s_mae_mm": raw["mean_mm"] if raw else None,
                    "clean_moving_1s_mae_mm": clean["mean_mm"] if clean else None,
                    "clean_moving_1s_p95_mm": clean["p95_mm"] if clean else None,
                })
            records.append(record)
    with (output / "session_summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=summary_fields)
        writer.writeheader(); writer.writerows(records)

    lines = [
        "# 2026-10-09 PICO—NOKOV 时间对齐与失跟排查", "",
        "## 方法与解释范围", "",
        "- 两设备记录在同一台主机，使用 `host_receive_perf_ns`/`receive_perf_ns` 这一共同单调时钟配对。另用 250 ms 位移包络尝试估计 ±150 ms 内的常数偏移；只有相关系数 ≥0.7、距 50 ms 以外的次优峰差 ≥0.03 且峰值不在边界才应用。今天各会话的运动峰都过宽或相关性不足，因此全部保持 0 ms 主机时钟配对。主机接收延迟未校准，没有硬件共同触发，不能宣称设备时间已精确同步。",
        "- 首末差：在共同时间范围的起止各 0.5 s 取位置中位数，再比较位移模长。它与旧报告使用的三对象共同范围不同，数值可能略有变化。",
        "- 局部误差：每 0.25 s 取一个长度 1 s 的同时间窗，比较 PICO 与 NOKOV 位移模长；只把 NOKOV 位移 ≥5 mm 的窗口计入运动误差。窗口高度重叠，均值用于描述这批数据，不当作独立样本统计推断。",
        "- 疑似跳变：PICO 单步 ≥10 mm，同时 NOKOV 对应刚体在该步前后各 50 ms 的合计位移 <3 mm 且 <PICO 单步的 25%。剔除跨该时刻及前后 0.25 s 的窗口。冻结：NOKOV 1 s 位移 ≥10 mm、PICO <2 mm，剔除该窗口。数值异常、`stale`、`duplicate` 也在读入时过滤。",
        "- 清洗后误差是**保留运动窗口的位移模长平均绝对差**，不是全程首末误差，也不是完成坐标和安装外参标定后的三维位置精度。跳变之后若产生持续偏置，删除瞬间无法恢复全程首末位移。",
        "", "## 逐会话对比（主要运动 Tracker）", "",
        "| 会话 | 侧 | 对齐偏移 ms | 首末差 mm | 疑似跳变步 | 冻结运动窗 | 原始 1 s MAE mm | 保留段 MAE / P95 mm | 保留/运动窗 | 判读 |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for session in results:
        name = session["session"][-3:]
        side = "left" if name == "025" else "right"
        pair = session["pairs"][side]
        if pair["status"] != "ok":
            lines.append(f"| {name} | {side} | — | — | — | — | — | — | — | NOKOV 无可用轨迹 |")
            continue
        raw, clean = pair["raw_moving_1s_error"], pair["clean_moving_1s_error"]
        raw_text = f"{raw['mean_mm']:.1f}" if raw else "—"
        clean_text = f"{clean['mean_mm']:.1f} / {clean['p95_mm']:.1f}" if clean and pair["clean_moving_windows"] >= 10 else "—"
        if name in {"001", "005"}:
            note = "严重轨迹异常，不作精度结论"
        elif pair["clean_moving_windows"] < 10:
            note = "运动时位姿冻结，保留段不足"
        elif pair["jump_count"]:
            note = "剔除后仍有大波动" if clean and clean["p95_mm"] >= 20 else "疑似跳变；保留段可比较"
        elif pair["clock"]["status"] == "host_clock_only":
            note = "主机时钟诊断"
        else:
            note = "运动辅助对齐诊断"
        lines.append(
            f"| {name} | {side} | {pair['clock']['lag_s']*1000:+.0f} | "
            f"{pair['endpoint_abs_error_mm']:.1f} | {pair['jump_count']} | "
            f"{pair['frozen_moving_windows']} | {raw_text} | {clean_text} | "
            f"{pair['clean_moving_windows']}/{pair['moving_windows']} | {note} |"
        )
    later = []
    for session in results:
        number = session["session"][-3:]
        if number >= "010":
            later.append(session["pairs"]["left" if number == "025" else "right"])
    raw_count = sum(pair["moving_windows"] for pair in later)
    clean_count = sum(pair["clean_moving_windows"] for pair in later)
    raw_mean = sum(pair["raw_moving_1s_error"]["mean_mm"] * pair["moving_windows"] for pair in later) / raw_count
    clean_mean = sum(pair["clean_moving_1s_error"]["mean_mm"] * pair["clean_moving_windows"] for pair in later) / clean_count
    lines += [
        "", f"010–026 共 {raw_count} 个重叠运动窗口，其中保留 {clean_count} 个；按窗口加权的 1 s 位移模长 MAE 为 {raw_mean:.2f}→{clean_mean:.2f} mm。该汇总只覆盖主要运动的一侧，不代表全程三维位置精度。",
        "", "## 大误差定位", "",
        "- **001**：NOKOV 头显全部 6691 帧无效；右侧 PICO 首末移动约 234 mm，NOKOV 仅约 5 mm。检测到 15 个不匹配的 PICO 跳步，最大约 85 mm，不能据此计算可靠精度。",
        "- **004、007、008 的左侧**：尽管 NOKOV 左刚体基本静止，PICO 左侧仍分别出现约 124、16、21 mm 的首末位移；这些静止侧异常未并入上表的主要运动侧误差，详见 `session_summary.csv`。",
        "- **005**：右侧 172 个疑似跳步，最大约 1440 mm；运动包络无法可靠对齐。即使剩余窗口有数值，整段定位已被污染，不把该数值当准确误差。",
        "- **006–008**：右侧 NOKOV 首末移动约 324–410 mm，PICO 首末几乎 0 mm，运动窗口中绝大多数是位姿冻结；虽然 PICO 时间戳更新且元数据缺帧数为 0，仍不可当作正常追踪。",
        "- **009**：NOKOV 0 帧，不能比较。",
        "- **011**：右侧首末差约 10.3 mm，未发现本规则下的跳变或冻结；其误差不能归因于已检测到的失跟。",
        "- **012**：约 4.95 s 处 PICO 单步 26.8 mm，NOKOV 同一约 0.11 s 内仅移动约 0.3 mm。对齐后首末差约 38 mm；只删跳变邻域后，1 s 运动窗口 MAE 6.7→6.8 mm，说明首末偏差不能简单视为几帧尖峰。",
        "- **013–015**：首末差约 19.5、14.9、15.8 mm。013/014 有 1/2 个疑似跳步，015 无 ≥10 mm 的不匹配跳步；不能把这三次全部归因于丢帧。",
        "- **019**：14 个不匹配跳步，最大约 27.5 mm；首末差约 25.8 mm，保留运动窗口 MAE 7.6→7.0 mm。012/019 剔除后 P95 仍约 22.5/24.8 mm，不能把保留段均值当作稳定精度。后续偏置、Tracker 跟踪问题或安装刚体相对运动仍需现场核查，CSV 无法区分其物理原因。",
        "- **025**：左侧首末差约 13.9 mm，没有疑似跳步。旧报告显示 NOKOV 左刚体首末旋转约 178°，PICO 约 6°；需要先复核刚体姿态/安装，不能把该差值解释成 Tracker 丢失。",
        "- **时间偏移敏感性**：把配对偏移在 ±150 ms 内扫描，012 的首末差仍为 37.4–38.7 mm，019 为 23.5–26.7 mm。这两个大差值不是小幅时间平移即可消除。",
        "", "## 文件", "",
        "- `session_summary.csv`：每个会话左右 Tracker 的对齐和汇总指标。",
        "- `aligned_1s_windows.csv`：每个同时间窗的位移、误差以及剔除标记。",
        "- `analysis.json`：候选跳变时间、单步幅度、时间对齐信息和完整统计。",
        "- `anomaly_timeline.png`：006、012、019 右侧 Tracker 的同时间窗位移曲线与剔除标记。",
        "",
    ]
    (output / "report_zh.md").write_text("\n".join(lines), encoding="utf-8")

    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(3, 1, figsize=(12, 9), constrained_layout=True)
    for axis, number in zip(axes, ("006", "012", "019"), strict=True):
        sample = [row for row in rows if row["session"] == number and row["side"] == "right"]
        t = np.asarray([row["start_s"] for row in sample])
        pico = np.asarray([row["pico_mm"] for row in sample])
        nokov = np.asarray([row["nokov_mm"] for row in sample])
        rejected = np.asarray([row["frozen"] or row["jump_affected"] for row in sample])
        axis.plot(t, pico, label="PICO", color="#2675bb", linewidth=1.5)
        axis.plot(t, nokov, label="NOKOV", color="#279b74", linewidth=1.5)
        axis.scatter(t[rejected], pico[rejected], marker="x", s=18, color="#c33f36", label="excluded")
        axis.set_title(f"session {number}, right Tracker")
        axis.set_ylabel("1 s displacement (mm)")
        axis.grid(alpha=.25)
        axis.legend(loc="upper right", ncol=3)
    axes[-1].set_xlabel("time from common host-clock origin (s)")
    figure.savefig(output / "anomaly_timeline.png", dpi=160)
    plt.close(figure)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--date", default="20261009")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    sessions = sorted(Path("sessions").glob(f"session_pico_cal_{args.date}_*"))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    all_results, all_rows = [], []
    for session in sessions:
        p_ns, _, _ = load(session / "pico/pico_tracker_poses.csv", source="pico", identity="right")
        n_ns, _, _ = load(session / "nokov/nokov_rigid_bodies.csv", source="nokov", identity=PAIRS["right"])
        origin_ns = min(int(p_ns[0]), int(n_ns[0])) if len(n_ns) else int(p_ns[0])
        result = {"session": session.name, "pairs": {}}
        for side in PAIRS:
            pair, rows = analyze_pair(session, side, origin_ns)
            result["pairs"][side] = pair
            all_rows.extend(rows)
        all_results.append(result)
    with (args.output_dir / "aligned_1s_windows.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=["session", "side", "start_s", "end_s", "pico_mm", "nokov_mm", "abs_error_mm", "moving", "frozen", "jump_affected", "clean"])
        writer.writeheader(); writer.writerows(all_rows)
    (args.output_dir / "analysis.json").write_text(json.dumps(all_results, ensure_ascii=False, indent=2) + "\n")
    report_outputs(args.output_dir, all_results, all_rows)
    for result in all_results:
        for side, x in result["pairs"].items():
            if x["status"] == "ok":
                print(result["session"][-3:], side, "lag", round(x["clock"]["lag_s"] * 1000),
                      "corr", round(x["clock"]["correlation"], 3) if x["clock"]["correlation"] is not None else None,
                      "end", round(x["endpoint_abs_error_mm"], 1),
                      "raw", round(x["raw_moving_1s_error"]["mean_mm"], 1) if x["raw_moving_1s_error"] else None,
                      "clean", round(x["clean_moving_1s_error"]["mean_mm"], 1) if x["clean_moving_1s_error"] else None,
                      "jumps", x["jump_count"], "freeze", x["frozen_moving_windows"],
                      "kept", f"{x['clean_moving_windows']}/{x['moving_windows']}")


if __name__ == "__main__":
    main()
