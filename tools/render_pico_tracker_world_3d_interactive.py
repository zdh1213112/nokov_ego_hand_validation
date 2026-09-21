#!/usr/bin/env python3
"""Render calibrated PICO/NOKOV Tracker poses in one interactive NOKOV-world scene."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import (
    average_transforms,
    build_aligned_pair,
    inverse_transform,
    transform_from_record,
)
from render_pico_tracker_local_3d_interactive import nearest_indexes, rounded_list
from render_pico_tracker_overlay_3d_interactive import HTML_TEMPLATE


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session-dir", type=Path, required=True)
    parser.add_argument("--calibration-json", type=Path, required=True)
    parser.add_argument("--sync-json", type=Path)
    parser.add_argument("--nokov-rigid-body-csv", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--sample-hz", type=float, default=20.0)
    parser.add_argument("--pose-axis-length-mm", type=float, default=25.0)
    parser.add_argument("--world-alignment-duration-s", type=float, default=3.0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--allow-needs-review-sync", action="store_true")
    parser.add_argument("--allow-needs-review-calibration", action="store_true")
    return parser.parse_args()


def motion_from_initial(poses: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    position_mm = np.linalg.norm(poses[:, :3, 3] - poses[0, :3, 3], axis=1) * 1000.0
    relative_rotation = poses[0, :3, :3].T[None] @ poses[:, :3, :3]
    angle_deg = np.degrees(Rotation.from_matrix(relative_rotation).magnitude())
    return position_mm, angle_deg


def world_html_template() -> str:
    template = HTML_TEMPLATE
    replacements = {
        "PICO Tracker vs NOKOV — 初始帧归一化三维轨迹叠加":
            "PICO Tracker vs NOKOV — NOKOV世界交互式6DoF叠加",
        "位置方向叠加仅在 Tracker 与 NOKOV 刚体局部轴物理对齐时可解释；位移模长与旋转角误差不依赖固定轴向差。":
            "已应用刚体→设备固定外参和冻结的PICO世界→NOKOV世界变换；当前00123为同数据标定/评价诊断结果。",
        "const t=DATA.time[index],de=Math.abs(p.distance[index]-n.distance[index]),ae=Math.abs(p.angle[index]-n.angle[index]);document.getElementById(\"timeLabel\").textContent=`${t.toFixed(2)} / ${DATA.duration_s.toFixed(2)} s`;document.getElementById(\"readout\").textContent=`side: ${pair.name}    time: ${t.toFixed(2)} s    sync: ${DATA.sync_status}\\nPICO   distance=${p.distance[index].toFixed(2)} mm   rotation=${p.angle[index].toFixed(2)} deg\\nNOKOV  distance=${n.distance[index].toFixed(2)} mm   rotation=${n.angle[index].toFixed(2)} deg\\n|magnitude error|  position=${de.toFixed(2)} mm   rotation=${ae.toFixed(2)} deg`;":
            "const t=DATA.time[index],pe=pair.position_error[index],re=pair.rotation_error[index];document.getElementById(\"timeLabel\").textContent=`${t.toFixed(2)} / ${DATA.duration_s.toFixed(2)} s`;document.getElementById(\"readout\").textContent=`side: ${pair.name}    time: ${t.toFixed(2)} s    sync: ${DATA.sync_status}\\nPICO  XYZ = [${p.position[index].map(v=>v.toFixed(1)).join(\", \")}] mm\\nNOKOV XYZ = [${n.position[index].map(v=>v.toFixed(1)).join(\", \")}] mm\\nfull 6DoF error  position=${pe.toFixed(2)} mm   rotation=${re.toFixed(2)} deg`;",
    }
    for old, new in replacements.items():
        if old not in template:
            raise RuntimeError(f"interactive HTML template fragment not found: {old[:60]!r}")
        template = template.replace(old, new)
    return template


def main() -> int:
    args = parse_args()
    if min(
        args.sample_hz,
        args.pose_axis_length_mm,
        args.world_alignment_duration_s,
        args.max_interpolation_gap_s,
    ) <= 0:
        print("[FAIL] sample rate, lengths and durations must be positive", file=sys.stderr)
        return 2
    if args.output.suffix.lower() != ".html":
        print("[FAIL] --output must end in .html", file=sys.stderr)
        return 2

    try:
        session = args.session_dir.resolve()
        calibration_path = args.calibration_json.resolve()
        calibration = json.loads(calibration_path.read_text(encoding="utf-8-sig"))
        if calibration.get("schema") != "pico_nokov_joint_mount_extrinsics_v1":
            raise RuntimeError("unsupported calibration JSON schema")
        calibration_status = str(calibration.get("status", "unknown"))
        if calibration_status != "ok" and not args.allow_needs_review_calibration:
            raise RuntimeError("calibration status is not ok")

        sync_path = (args.sync_json or session / "synchronization" / "pico_nokov_sync.json").resolve()
        sync = json.loads(sync_path.read_text(encoding="utf-8-sig"))
        sync_status = str(sync.get("status", "unknown"))
        if sync_status != "ok" and not args.allow_needs_review_sync:
            raise RuntimeError("synchronization status is not ok")

        x_h = transform_from_record(calibration["T_BH_H"])
        prepared: list[dict[str, Any]] = []
        world_alignment_samples: list[np.ndarray] = []
        for name, record in calibration["pairs"].items():
            aligned = build_aligned_pair(
                session,
                sync,
                record["pico_tracker_serial"],
                calibration["nokov_head_rigid_body"],
                record["nokov_tracker_rigid_body"],
                args.max_interpolation_gap_s,
                nokov_pose_csv=args.nokov_rigid_body_csv,
            )
            elapsed = aligned.pico_relative_s - aligned.pico_relative_s[0]
            alignment = elapsed <= args.world_alignment_duration_s
            if np.count_nonzero(alignment) < 10:
                raise RuntimeError(f"too few world alignment poses for {name!r}")
            world_alignment_samples.extend(
                aligned.nokov_head_rigid[alignment]
                @ x_h[None]
                @ inverse_transform(aligned.pico_head[alignment])
            )
            prepared.append({"name": name, "record": record, "aligned": aligned, "time": elapsed})

        y_nokov_from_pico = average_transforms(np.asarray(world_alignment_samples))
        for item in prepared:
            aligned = item["aligned"]
            x_s = transform_from_record(item["record"]["T_Bs_Ts"])
            item["pico"] = y_nokov_from_pico[None] @ aligned.pico_tracker
            item["nokov"] = aligned.nokov_tracker_rigid @ x_s[None]

        duration = min(float(item["time"][-1]) for item in prepared)
        grid = np.arange(0.0, duration + 0.5 / args.sample_hz, 1.0 / args.sample_hz)
        grid = grid[grid <= duration]
        output_pairs: list[dict[str, Any]] = []
        for item in prepared:
            indexes = nearest_indexes(item["time"], grid)
            available = np.abs(item["time"][indexes] - grid) <= 0.5 * args.max_interpolation_gap_s
            pico = item["pico"][indexes]
            nokov = item["nokov"][indexes]
            pico_position = pico[:, :3, 3] * 1000.0
            nokov_position = nokov[:, :3, 3] * 1000.0
            all_positions = np.vstack([pico_position, nokov_position, np.zeros((1, 3))])
            low, high = np.min(all_positions, axis=0), np.max(all_positions, axis=0)
            center = 0.5 * (low + high)
            half = 0.56 * max(float(np.max(high - low)), 2 * args.pose_axis_length_mm, 20.0)
            delta_rotation = np.swapaxes(nokov[:, :3, :3], 1, 2) @ pico[:, :3, :3]
            position_error = np.linalg.norm(pico_position - nokov_position, axis=1)
            rotation_error = np.degrees(Rotation.from_matrix(delta_rotation).magnitude())

            def system_payload(poses: np.ndarray, position: np.ndarray) -> dict[str, Any]:
                distance, angle = motion_from_initial(poses)
                return {
                    "available": available.tolist(),
                    "position": rounded_list(position, 3),
                    "rotation": rounded_list(poses[:, :3, :3].reshape(-1, 9), 6),
                    "distance": rounded_list(distance, 3),
                    "angle": rounded_list(angle, 4),
                }

            output_pairs.append({
                "name": item["name"],
                "limits": {"center": rounded_list(center, 3), "half": round(half, 3)},
                "pico": system_payload(pico, pico_position),
                "nokov": system_payload(nokov, nokov_position),
                "position_error": rounded_list(position_error, 3),
                "rotation_error": rounded_list(rotation_error, 4),
            })

        payload = {
            "schema": "pico_tracker_nokov_world_overlay_3d_interactive_v1",
            "session_dir": str(session),
            "calibration_json": str(calibration_path),
            "calibration_status": calibration_status,
            "sync_json": str(sync_path),
            "sync_status": sync_status,
            "nokov_rigid_body_csv": str(
                args.nokov_rigid_body_csv.resolve()
                if args.nokov_rigid_body_csv is not None
                else session / "nokov" / "nokov_rigid_bodies.csv"
            ),
            "T_nokov_world_from_pico_world": rounded_list(y_nokov_from_pico, 9),
            "world_alignment_duration_s": args.world_alignment_duration_s,
            "sample_hz": args.sample_hz,
            "duration_s": float(grid[-1]),
            "pose_axis_length_mm": args.pose_axis_length_mm,
            "time": rounded_list(grid, 4),
            "pairs": output_pairs,
            "important": (
                "Both trajectories are physically expressed in NOKOV world after applying "
                "the calibrated rigid-to-device extrinsics and one frozen world transform."
            ),
        }
        output = args.output.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        safe_json = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
        output.write_text(world_html_template().replace("__DATA_JSON__", safe_json), encoding="utf-8")
        report = {
            "schema": payload["schema"],
            "output": str(output),
            "calibration_status": calibration_status,
            "sync_status": sync_status,
            "sample_hz": args.sample_hz,
            "duration_s": float(grid[-1]),
            "sample_count": int(len(grid)),
            "self_contained_offline_html": True,
            "interaction": "same NOKOV-world scene; side/system toggles; orbit, pan, zoom; timeline and playback",
            "important": payload["important"],
        }
        output.with_suffix(".json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] cannot prepare interactive NOKOV-world overlay: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
