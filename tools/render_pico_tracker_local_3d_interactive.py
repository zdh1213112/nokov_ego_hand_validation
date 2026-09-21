#!/usr/bin/env python3
"""Write an offline interactive HTML for four initial-local PICO/NOKOV trajectories."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import build_aligned_pair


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
    parser.add_argument("--sample-hz", type=float, default=20.0)
    parser.add_argument("--pose-axis-length-mm", type=float, default=25.0)
    parser.add_argument("--max-interpolation-gap-s", type=float, default=0.05)
    parser.add_argument("--allow-needs-review-sync", action="store_true")
    return parser.parse_args()


def parse_pairs(values: list[str]) -> list[dict[str, str]]:
    pairs: list[dict[str, str]] = []
    names: set[str] = set()
    for value in values:
        fields = [field.strip() for field in value.split(",")]
        if len(fields) != 3 or not all(fields):
            raise ValueError(f"invalid --pair {value!r}; expected NAME,PICO_SERIAL,NOKOV_RIGID")
        name, serial, rigid = fields
        if name in names:
            raise ValueError(f"duplicate pair name {name!r}")
        names.add(name)
        pairs.append({"name": name, "serial": serial, "rigid": rigid})
    return pairs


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
    use_left = np.abs(time_s[left] - grid) <= np.abs(time_s[right] - grid)
    return np.where(use_left, left, right)


def rounded_list(values: np.ndarray, decimals: int) -> list[Any]:
    return np.round(np.asarray(values, dtype=np.float64), decimals=decimals).tolist()


HTML_TEMPLATE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PICO Tracker vs NOKOV — 可交互初始局部三维轨迹</title>
<style>
  :root { color-scheme: light; font-family: system-ui, -apple-system, "Segoe UI", sans-serif; }
  body { margin: 0; background: #f5f7fa; color: #17202a; }
  header { padding: 12px 18px 6px; text-align: center; }
  h1 { margin: 0 0 5px; font-size: 21px; font-weight: 650; }
  .warning { color: #7d3c0c; font-size: 13px; }
  #toolbar { display: flex; flex-wrap: wrap; gap: 9px 15px; align-items: center;
    justify-content: center; padding: 8px 14px; background: white; border-block: 1px solid #d9dee5; }
  button, select, input { font: inherit; }
  button { padding: 5px 11px; cursor: pointer; }
  #timeline { width: min(520px, 52vw); }
  #stageWrap { position: relative; width: 100%; height: calc(100vh - 175px); min-height: 560px; }
  #stage { width: 100%; height: 100%; display: block; cursor: grab; touch-action: none; }
  #stage.dragging { cursor: grabbing; }
  #readout { position: absolute; left: 50%; top: 10px; transform: translateX(-50%);
    white-space: pre; padding: 6px 10px; border: 1px solid #aeb6bf; border-radius: 5px;
    background: rgba(255,255,255,.91); font: 13px/1.35 ui-monospace, monospace; pointer-events: none; }
  .help { text-align: center; padding: 5px; color: #566573; font-size: 12px; }
</style>
</head>
<body>
<header>
  <h1>PICO Tracker vs NOKOV — 可交互初始局部三维轨迹</h1>
  <div class="warning">四个独立初始局部空间；没有使用 Q、世界变换或安装外参进行轨迹叠加。</div>
</header>
<div id="toolbar">
  <button id="play">播放</button>
  <button id="restart">回到起点</button>
  <label>时间 <input id="timeline" type="range" min="0" value="0" step="1"></label>
  <span id="timeLabel">0.00 s</span>
  <label>速度 <select id="speed"><option value="0.5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select></label>
  <label>轨迹尾长 <input id="trail" type="range" min="0" max="30" value="5" step="1"></label>
  <span id="trailLabel">5 s</span>
  <label><input id="fullPath" type="checkbox" checked> 淡显完整轨迹</label>
  <button id="resetView">重置视角</button>
</div>
<div id="stageWrap">
  <canvas id="stage"></canvas>
  <div id="readout"></div>
</div>
<div class="help">鼠标拖动：同步旋转四个视图　滚轮：缩放　双击：重置视角　空格：播放/暂停</div>
<script>
"use strict";
const DATA = __DATA_JSON__;
const canvas = document.getElementById("stage");
const ctx = canvas.getContext("2d");
const timeline = document.getElementById("timeline");
const timeLabel = document.getElementById("timeLabel");
const trail = document.getElementById("trail");
const trailLabel = document.getElementById("trailLabel");
const readout = document.getElementById("readout");
const fullPath = document.getElementById("fullPath");
const playButton = document.getElementById("play");
let index = 0, playhead = 0, playing = false, lastClock = 0;
let azimuth = -0.72, elevation = 0.42, zoom = 1.0;
let dragging = false, lastPointerX = 0, lastPointerY = 0;
timeline.max = String(DATA.time.length - 1);
trail.max = String(Math.ceil(DATA.duration_s));

function resizeCanvas() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const rect = canvas.getBoundingClientRect();
  canvas.width = Math.max(1, Math.round(rect.width * dpr));
  canvas.height = Math.max(1, Math.round(rect.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}

function rotatePoint(p, center) {
  const x = p[0] - center[0], y = p[1] - center[1], z = p[2] - center[2];
  const ca = Math.cos(azimuth), sa = Math.sin(azimuth);
  const ce = Math.cos(elevation), se = Math.sin(elevation);
  const x1 = ca * x - sa * y;
  const y1 = sa * x + ca * y;
  return [x1, se * y1 + ce * z, ce * y1 - se * z];
}

function project(p, panel, limits) {
  const q = rotatePoint(p, limits.center);
  const scale = Math.min(panel.w, panel.h) * 0.42 * zoom / limits.half;
  return [panel.cx + q[0] * scale, panel.cy - q[1] * scale, q[2]];
}

function drawSegment(a, b, panel, limits, color, width, alpha=1) {
  const pa = project(a, panel, limits), pb = project(b, panel, limits);
  ctx.globalAlpha = alpha; ctx.strokeStyle = color; ctx.lineWidth = width;
  ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]); ctx.stroke();
  ctx.globalAlpha = 1;
}

function drawPolyline(points, available, begin, end, panel, limits, color, width, alpha=1) {
  if (end <= begin) return;
  ctx.globalAlpha = alpha; ctx.strokeStyle = color; ctx.lineWidth = width;
  ctx.beginPath(); let drawing=false;
  for (let i=begin; i<=end; ++i) {
    if (!available[i]) { drawing=false; continue; }
    const p=project(points[i],panel,limits);
    if (drawing) ctx.lineTo(p[0],p[1]); else { ctx.moveTo(p[0],p[1]); drawing=true; }
  }
  ctx.stroke(); ctx.globalAlpha = 1;
}

function drawReferenceAxes(panel, limits) {
  const o = [0,0,0], length = limits.half * 0.28;
  const axes = [[[length,0,0],"#c0392b","X"], [[0,length,0],"#229954","Y"], [[0,0,length],"#2471a3","Z"]];
  for (const [end,color,label] of axes) {
    drawSegment(o,end,panel,limits,color,1.5,.55);
    const p = project(end,panel,limits); ctx.fillStyle=color; ctx.font="11px sans-serif"; ctx.fillText(label,p[0]+3,p[1]-3);
  }
  const po = project(o,panel,limits); ctx.fillStyle="#111"; ctx.beginPath(); ctx.arc(po[0],po[1],3.2,0,Math.PI*2); ctx.fill();
}

function drawPoseAxes(system, panel, limits) {
  const p = system.position[index], r = system.rotation[index], len = DATA.pose_axis_length_mm;
  const colors = ["#d62728", "#2ca02c", "#1f77b4"];
  for (let a=0; a<3; ++a) {
    const end = [p[0] + r[a]*len, p[1] + r[3+a]*len, p[2] + r[6+a]*len];
    drawSegment(p,end,panel,limits,colors[a],2.6,1);
  }
}

function drawPanel(pair, systemName, panel, title) {
  const system = pair[systemName], limits = pair.limits;
  ctx.fillStyle="#fff"; ctx.strokeStyle="#c7cdd4"; ctx.lineWidth=1;
  ctx.fillRect(panel.x,panel.y,panel.w,panel.h); ctx.strokeRect(panel.x+.5,panel.y+.5,panel.w-1,panel.h-1);
  ctx.save(); ctx.beginPath(); ctx.rect(panel.x,panel.y,panel.w,panel.h); ctx.clip();
  drawReferenceAxes(panel,limits);
  if (fullPath.checked) drawPolyline(system.position,system.available,0,system.position.length-1,panel,limits,system.color,1,.18);
  const trailFrames = Math.round(Number(trail.value) * DATA.sample_hz);
  drawPolyline(system.position,system.available,Math.max(0,index-trailFrames),index,panel,limits,system.color,2.4,.95);
  if (system.available[index]) {
    drawSegment([0,0,0],system.position[index],panel,limits,"#59636e",1,.55);
    drawPoseAxes(system,panel,limits);
    const pp=project(system.position[index],panel,limits); ctx.fillStyle=system.color; ctx.beginPath(); ctx.arc(pp[0],pp[1],5,0,Math.PI*2);ctx.fill();
  }
  ctx.restore();
  ctx.fillStyle="#17202a"; ctx.font="600 14px sans-serif"; ctx.fillText(title,panel.x+10,panel.y+21);
  ctx.fillStyle="#5d6d7e"; ctx.font="11px sans-serif"; ctx.fillText(`equal scale ±${limits.half.toFixed(0)} mm`,panel.x+10,panel.y+38);
}

function panels() {
  const w=canvas.clientWidth,h=canvas.clientHeight, gap=10, top=68, side=12;
  const pw=(w-side*2-gap)/2, ph=(h-top-gap-12)/2;
  return [
    {x:side,y:top,w:pw,h:ph,cx:side+pw/2,cy:top+ph/2+8},
    {x:side+pw+gap,y:top,w:pw,h:ph,cx:side+pw+gap+pw/2,cy:top+ph/2+8},
    {x:side,y:top+ph+gap,w:pw,h:ph,cx:side+pw/2,cy:top+ph+gap+ph/2+8},
    {x:side+pw+gap,y:top+ph+gap,w:pw,h:ph,cx:side+pw+gap+pw/2,cy:top+ph+gap+ph/2+8}
  ];
}

function draw() {
  if (!DATA.time.length) return;
  index=Math.max(0,Math.min(DATA.time.length-1,index)); timeline.value=String(index);
  ctx.clearRect(0,0,canvas.clientWidth,canvas.clientHeight);
  const ps=panels();
  drawPanel(DATA.pairs[0],"pico",ps[0],`${DATA.pairs[0].name} — PICO Tracker own initial-local frame`);
  drawPanel(DATA.pairs[0],"nokov",ps[1],`${DATA.pairs[0].name} — NOKOV rigid own initial-local frame`);
  drawPanel(DATA.pairs[1],"pico",ps[2],`${DATA.pairs[1].name} — PICO Tracker own initial-local frame`);
  drawPanel(DATA.pairs[1],"nokov",ps[3],`${DATA.pairs[1].name} — NOKOV rigid own initial-local frame`);
  const t=DATA.time[index]; timeLabel.textContent=`${t.toFixed(2)} / ${DATA.duration_s.toFixed(2)} s`;
  const lines=[`time: ${t.toFixed(2)} / ${DATA.duration_s.toFixed(2)} s    sync: ${DATA.sync_status}`];
  for (const pair of DATA.pairs) {
    if (pair.nokov.available[index]) {
      const de=Math.abs(pair.pico.distance[index]-pair.nokov.distance[index]);
      const ae=Math.abs(pair.pico.angle[index]-pair.nokov.angle[index]);
      lines.push(`${pair.name.padStart(5)}: |distance magnitude error|=${de.toFixed(2).padStart(6)} mm   |rotation magnitude error|=${ae.toFixed(2).padStart(5)} deg`);
    } else lines.push(`${pair.name.padStart(5)}: missing NOKOV truth — long gap not filled`);
  }
  readout.textContent=lines.join("\n");
}

function setPlaying(value) { playing=value; playButton.textContent=value?"暂停":"播放"; lastClock=performance.now(); }
function animation(clock) {
  if (playing) {
    const dt=(clock-lastClock)/1000*Number(document.getElementById("speed").value); lastClock=clock;
    playhead += dt*DATA.sample_hz;
    if (playhead>=DATA.time.length-1) { playhead=DATA.time.length-1; setPlaying(false); }
    index=Math.round(playhead); draw();
  } else lastClock=clock;
  requestAnimationFrame(animation);
}
playButton.addEventListener("click",()=>setPlaying(!playing));
document.getElementById("restart").addEventListener("click",()=>{index=0;playhead=0;setPlaying(false);draw();});
timeline.addEventListener("input",()=>{index=Number(timeline.value);playhead=index;setPlaying(false);draw();});
trail.addEventListener("input",()=>{trailLabel.textContent=`${trail.value} s`;draw();});
fullPath.addEventListener("change",draw);
function resetView(){azimuth=-0.72;elevation=.42;zoom=1;draw();}
document.getElementById("resetView").addEventListener("click",resetView);
canvas.addEventListener("dblclick",resetView);
canvas.addEventListener("pointerdown",e=>{dragging=true;lastPointerX=e.clientX;lastPointerY=e.clientY;canvas.setPointerCapture(e.pointerId);canvas.classList.add("dragging");});
canvas.addEventListener("pointermove",e=>{if(!dragging)return;azimuth+=(e.clientX-lastPointerX)*.008;elevation=Math.max(-1.45,Math.min(1.45,elevation+(e.clientY-lastPointerY)*.008));lastPointerX=e.clientX;lastPointerY=e.clientY;draw();});
canvas.addEventListener("pointerup",e=>{dragging=false;canvas.releasePointerCapture(e.pointerId);canvas.classList.remove("dragging");});
canvas.addEventListener("wheel",e=>{e.preventDefault();zoom=Math.max(.35,Math.min(5,zoom*Math.exp(-e.deltaY*.001)));draw();},{passive:false});
window.addEventListener("keydown",e=>{if(e.code==="Space"){e.preventDefault();setPlaying(!playing);}});
window.addEventListener("resize",resizeCanvas);
resizeCanvas(); requestAnimationFrame(animation);
</script>
</body>
</html>
"""


def main() -> int:
    args = parse_args()
    if min(args.sample_hz, args.pose_axis_length_mm, args.max_interpolation_gap_s) <= 0:
        print("[FAIL] sample rate, pose-axis length and interpolation gap must be positive", file=sys.stderr)
        return 2
    if args.output.suffix.lower() != ".html":
        print("[FAIL] --output must end in .html", file=sys.stderr)
        return 2
    try:
        pairs = parse_pairs(args.pair)
        if len(pairs) != 2:
            raise ValueError("this four-panel renderer requires exactly two --pair values")
        session = args.session_dir.resolve()
        sync_path = (args.sync_json or session / "synchronization" / "pico_nokov_sync.json").resolve()
        sync = json.loads(sync_path.read_text(encoding="utf-8-sig"))
        sync_status = str(sync.get("status", "unknown"))
        if sync_status != "ok" and not args.allow_needs_review_sync:
            raise RuntimeError(
                "synchronization status is not ok; use --allow-needs-review-sync for diagnostics"
            )
        prepared: list[dict[str, Any]] = []
        for pair in pairs:
            aligned = build_aligned_pair(
                session, sync, pair["serial"], args.nokov_head_rigid_body,
                pair["rigid"], args.max_interpolation_gap_s,
                nokov_pose_csv=args.nokov_rigid_body_csv,
            )
            prepared.append({
                "pair": pair,
                "time": aligned.pico_relative_s - aligned.pico_relative_s[0],
                "pico": local_pose(aligned.pico_tracker),
                "nokov": local_pose(aligned.nokov_tracker_rigid),
            })
        duration = min(float(item["time"][-1]) for item in prepared)
        grid = np.arange(0.0, duration + 0.5 / args.sample_hz, 1.0 / args.sample_hz)
        grid = grid[grid <= duration]
        output_pairs: list[dict[str, Any]] = []
        for item in prepared:
            indexes = nearest_indexes(item["time"], grid)
            available = np.abs(item["time"][indexes] - grid) <= 0.5 * args.max_interpolation_gap_s
            pico_position = item["pico"][0][indexes]
            nokov_position = item["nokov"][0][indexes]
            all_positions = np.vstack([pico_position, nokov_position, np.zeros((1, 3))])
            low, high = np.min(all_positions, axis=0), np.max(all_positions, axis=0)
            center = 0.5 * (low + high)
            half = 0.56 * max(float(np.max(high - low)), 2 * args.pose_axis_length_mm, 20.0)

            def system_payload(name: str, color: str) -> dict[str, Any]:
                position, rotation, distance, angle = item[name]
                return {
                    "color": color,
                    "available": available.tolist(),
                    "position": rounded_list(position[indexes], 3),
                    "rotation": rounded_list(rotation[indexes].reshape(-1, 9), 6),
                    "distance": rounded_list(distance[indexes], 3),
                    "angle": rounded_list(angle[indexes], 4),
                }

            output_pairs.append({
                "name": item["pair"]["name"],
                "limits": {"center": rounded_list(center, 3), "half": round(half, 3)},
                "pico": system_payload("pico", "#1f77b4"),
                "nokov": system_payload("nokov", "#ff7f0e"),
            })
        payload = {
            "schema": "pico_tracker_nokov_initial_local_3d_interactive_v1",
            "session_dir": str(session),
            "sync_json": str(sync_path),
            "sync_status": sync_status,
            "nokov_rigid_body_csv": (
                str(args.nokov_rigid_body_csv.resolve())
                if args.nokov_rigid_body_csv else
                str(session / "nokov" / "nokov_rigid_bodies.csv")
            ),
            "sample_hz": args.sample_hz,
            "duration_s": float(grid[-1]),
            "pose_axis_length_mm": args.pose_axis_length_mm,
            "time": rounded_list(grid, 4),
            "pairs": output_pairs,
            "important": (
                "Four independent initial-local 3D spaces. No Q, world transform, "
                "mount extrinsic or TCP transform is used."
            ),
        }
        output = args.output.resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        safe_json = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
        output.write_text(HTML_TEMPLATE.replace("__DATA_JSON__", safe_json), encoding="utf-8")
        report = {
            "schema": payload["schema"], "output": str(output), "sync_status": sync_status,
            "sample_hz": args.sample_hz, "duration_s": float(grid[-1]),
            "sample_count": int(len(grid)), "self_contained_offline_html": True,
            "interaction": "drag rotate, wheel zoom, synchronized play/pause and timeline",
            "important": payload["important"],
        }
        output.with_suffix(".json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] cannot prepare interactive local 3D page: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
