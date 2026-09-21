#!/usr/bin/env python3
"""Write an offline interactive overlay of PICO and NOKOV initial-local trajectories."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any

import numpy as np

from pico_tracker_validation_core import build_aligned_pair
from render_pico_tracker_local_3d_interactive import (
    local_pose,
    nearest_indexes,
    parse_pairs,
    rounded_list,
)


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


HTML_TEMPLATE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>PICO Tracker vs NOKOV — 三维叠加交互检查</title>
<style>
:root{color-scheme:light;font-family:system-ui,-apple-system,"Segoe UI",sans-serif}*{box-sizing:border-box}
body{margin:0;background:#eef2f6;color:#17202a;overflow:hidden}header{text-align:center;padding:9px 14px 6px;background:#fff}
h1{font-size:20px;margin:0 0 3px}.warning{font-size:12px;color:#7d3c0c}
#toolbar{display:flex;flex-wrap:wrap;gap:7px 13px;align-items:center;justify-content:center;padding:7px 10px;background:#fff;border-block:1px solid #d5dbe2}
button,select,input{font:inherit}button{padding:4px 9px;cursor:pointer}#timeline{width:min(500px,42vw)}
#wrap{position:relative;height:calc(100vh - 147px);min-height:520px}canvas{display:block;width:100%;height:100%;background:#fff;cursor:grab;touch-action:none}
canvas.dragging{cursor:grabbing}.card{position:absolute;padding:7px 10px;border:1px solid #abb2b9;border-radius:6px;background:rgba(255,255,255,.91);font:13px/1.45 ui-monospace,monospace;pointer-events:none;white-space:pre}
#readout{left:12px;top:12px}#legend{right:12px;top:12px;font-family:system-ui,sans-serif}.blue{color:#1261a0}.orange{color:#c75b00}
#help{position:absolute;bottom:8px;left:50%;transform:translateX(-50%);padding:5px 9px;background:rgba(255,255,255,.9);font-size:12px;color:#566573;white-space:nowrap;border-radius:5px}
</style></head>
<body><header><h1>PICO Tracker vs NOKOV — 初始帧归一化三维轨迹叠加</h1>
<div class="warning">位置方向叠加仅在 Tracker 与 NOKOV 刚体局部轴物理对齐时可解释；位移模长与旋转角误差不依赖固定轴向差。</div></header>
<div id="toolbar">
<label>侧别 <select id="pair"></select></label><button id="play">播放</button><button id="restart">起点</button>
<label>时间 <input id="timeline" type="range" min="0" value="0" step="1"></label><span id="timeLabel">0.00 s</span>
<label>速度 <select id="speed"><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select></label>
<label>尾迹 <input id="trail" type="range" min="0" value="5" step="1"></label><span id="trailLabel">5 s</span>
<label><input id="picoOn" type="checkbox" checked>PICO</label><label><input id="nokovOn" type="checkbox" checked>NOKOV</label>
<label><input id="fullPath" type="checkbox" checked>完整轨迹</label><label><input id="poseAxes" type="checkbox" checked>当前坐标轴</label>
<button data-view="iso">等轴</button><button data-view="xy">俯视XY</button><button data-view="xz">正视XZ</button><button data-view="yz">侧视YZ</button><button id="reset">重置</button>
</div>
<div id="wrap"><canvas id="stage"></canvas><div id="readout" class="card"></div>
<div id="legend" class="card"><span class="blue">━━ PICO</span>　<span class="orange">┅┅ NOKOV</span><br>红/绿/蓝短轴：局部 X/Y/Z</div>
<div id="help">左键拖动：旋转　右键或 Shift+拖动：平移　滚轮：缩放　空格：播放　1/2：切换左右　R：重置</div></div>
<script>"use strict";
const DATA=__DATA_JSON__,canvas=document.getElementById("stage"),ctx=canvas.getContext("2d"),timeline=document.getElementById("timeline"),pairSelect=document.getElementById("pair");
let index=0,playhead=0,playing=false,lastClock=0,az=-.72,el=.42,zoom=1,panX=0,panY=0,drag=false,panMode=false,lastX=0,lastY=0;
DATA.pairs.forEach((p,i)=>{const o=document.createElement("option");o.value=i;o.textContent=p.name;pairSelect.appendChild(o)});timeline.max=DATA.time.length-1;document.getElementById("trail").max=Math.ceil(DATA.duration_s);
function resize(){const d=Math.min(devicePixelRatio||1,2),r=canvas.getBoundingClientRect();canvas.width=Math.round(r.width*d);canvas.height=Math.round(r.height*d);ctx.setTransform(d,0,0,d,0,0);draw()}
function rot(p,c){let x=p[0]-c[0],y=p[1]-c[1],z=p[2]-c[2],ca=Math.cos(az),sa=Math.sin(az),ce=Math.cos(el),se=Math.sin(el),x1=ca*x-sa*y,y1=sa*x+ca*y;return[x1,se*y1+ce*z,ce*y1-se*z]}
function project(p,L){const q=rot(p,L.center),s=Math.min(canvas.clientWidth,canvas.clientHeight)*.42*zoom/L.half;return[canvas.clientWidth/2+panX+q[0]*s,canvas.clientHeight/2+panY-q[1]*s,q[2]]}
function seg(a,b,L,color,w=1,alpha=1,dash=[]){const p=project(a,L),q=project(b,L);ctx.globalAlpha=alpha;ctx.strokeStyle=color;ctx.lineWidth=w;ctx.setLineDash(dash);ctx.beginPath();ctx.moveTo(p[0],p[1]);ctx.lineTo(q[0],q[1]);ctx.stroke();ctx.setLineDash([]);ctx.globalAlpha=1}
function path(sys,L,begin,end,color,w,alpha,dash=[]){ctx.globalAlpha=alpha;ctx.strokeStyle=color;ctx.lineWidth=w;ctx.setLineDash(dash);ctx.beginPath();let on=false;for(let i=begin;i<=end;i++){if(!sys.available[i]){on=false;continue}const p=project(sys.position[i],L);if(on)ctx.lineTo(p[0],p[1]);else{ctx.moveTo(p[0],p[1]);on=true}}ctx.stroke();ctx.setLineDash([]);ctx.globalAlpha=1}
function refAxes(L){const n=L.half*.32,o=[0,0,0];[[[n,0,0],"#c0392b","X"],[[0,n,0],"#229954","Y"],[[0,0,n],"#2471a3","Z"]].forEach(a=>{seg(o,a[0],L,a[1],1.5,.55);const p=project(a[0],L);ctx.fillStyle=a[1];ctx.font="12px sans-serif";ctx.fillText(a[2],p[0]+4,p[1]-4)});const p=project(o,L);ctx.fillStyle="#111";ctx.beginPath();ctx.arc(p[0],p[1],4,0,Math.PI*2);ctx.fill()}
function pose(sys,L){if(!sys.available[index])return;const p=sys.position[index],r=sys.rotation[index],n=DATA.pose_axis_length_mm,c=["#d62728","#2ca02c","#1f77b4"];for(let a=0;a<3;a++)seg(p,[p[0]+r[a]*n,p[1]+r[3+a]*n,p[2]+r[6+a]*n],L,c[a],3)}
function dot(sys,L,color){if(!sys.available[index])return;const p=project(sys.position[index],L);ctx.fillStyle=color;ctx.beginPath();ctx.arc(p[0],p[1],6,0,Math.PI*2);ctx.fill()}
function draw(){if(!DATA.time.length)return;index=Math.max(0,Math.min(DATA.time.length-1,index));timeline.value=index;ctx.clearRect(0,0,canvas.clientWidth,canvas.clientHeight);const pair=DATA.pairs[Number(pairSelect.value)],L=pair.limits,p=pair.pico,n=pair.nokov,trailN=Math.round(Number(document.getElementById("trail").value)*DATA.sample_hz),begin=Math.max(0,index-trailN);refAxes(L);
 const fp=document.getElementById("fullPath").checked,po=document.getElementById("picoOn").checked,no=document.getElementById("nokovOn").checked,axes=document.getElementById("poseAxes").checked;
 if(po){if(fp)path(p,L,0,p.position.length-1,"#1f77b4",1,.17);path(p,L,begin,index,"#1f77b4",3,.95);if(axes)pose(p,L);dot(p,L,"#1f77b4")}
 if(no){if(fp)path(n,L,0,n.position.length-1,"#ff7f0e",1,.2,[5,4]);path(n,L,begin,index,"#ff7f0e",3,.95,[8,5]);if(axes)pose(n,L);dot(n,L,"#ff7f0e")}
 if(po&&no&&p.available[index]&&n.available[index])seg(p.position[index],n.position[index],L,"#555",1,.5,[3,3]);
 const t=DATA.time[index],de=Math.abs(p.distance[index]-n.distance[index]),ae=Math.abs(p.angle[index]-n.angle[index]);document.getElementById("timeLabel").textContent=`${t.toFixed(2)} / ${DATA.duration_s.toFixed(2)} s`;document.getElementById("readout").textContent=`side: ${pair.name}    time: ${t.toFixed(2)} s    sync: ${DATA.sync_status}\nPICO   distance=${p.distance[index].toFixed(2)} mm   rotation=${p.angle[index].toFixed(2)} deg\nNOKOV  distance=${n.distance[index].toFixed(2)} mm   rotation=${n.angle[index].toFixed(2)} deg\n|magnitude error|  position=${de.toFixed(2)} mm   rotation=${ae.toFixed(2)} deg`;}
function setPlay(v){playing=v;document.getElementById("play").textContent=v?"暂停":"播放";lastClock=performance.now()}
function animate(c){if(playing){playhead+=(c-lastClock)/1000*Number(document.getElementById("speed").value)*DATA.sample_hz;lastClock=c;if(playhead>=DATA.time.length-1){playhead=DATA.time.length-1;setPlay(false)}index=Math.round(playhead);draw()}else lastClock=c;requestAnimationFrame(animate)}
function reset(){az=-.72;el=.42;zoom=1;panX=panY=0;draw()}document.getElementById("play").onclick=()=>setPlay(!playing);document.getElementById("restart").onclick=()=>{index=playhead=0;setPlay(false);draw()};document.getElementById("reset").onclick=reset;
timeline.oninput=()=>{index=playhead=Number(timeline.value);setPlay(false);draw()};pairSelect.onchange=()=>{reset()};["trail","picoOn","nokovOn","fullPath","poseAxes"].forEach(id=>document.getElementById(id).oninput=()=>{if(id==="trail")document.getElementById("trailLabel").textContent=document.getElementById(id).value+" s";draw()});
document.querySelectorAll("[data-view]").forEach(b=>b.onclick=()=>{const v=b.dataset.view;if(v==="xy"){az=0;el=Math.PI/2}else if(v==="xz"){az=0;el=0}else if(v==="yz"){az=Math.PI/2;el=0}else{az=-.72;el=.42}panX=panY=0;draw()});
canvas.oncontextmenu=e=>e.preventDefault();canvas.onpointerdown=e=>{drag=true;panMode=e.button===2||e.shiftKey;lastX=e.clientX;lastY=e.clientY;canvas.setPointerCapture(e.pointerId);canvas.classList.add("dragging")};canvas.onpointermove=e=>{if(!drag)return;const dx=e.clientX-lastX,dy=e.clientY-lastY;if(panMode){panX+=dx;panY+=dy}else{az+=dx*.008;el=Math.max(-1.55,Math.min(1.55,el+dy*.008))}lastX=e.clientX;lastY=e.clientY;draw()};canvas.onpointerup=e=>{drag=false;canvas.releasePointerCapture(e.pointerId);canvas.classList.remove("dragging")};canvas.onwheel=e=>{e.preventDefault();zoom=Math.max(.2,Math.min(12,zoom*Math.exp(-e.deltaY*.001)));draw()};canvas.ondblclick=reset;
window.onkeydown=e=>{if(e.code==="Space"){e.preventDefault();setPlay(!playing)}else if(e.key==="1"||e.key==="2"){pairSelect.value=Number(e.key)-1;reset()}else if(e.key.toLowerCase()==="r")reset()};window.onresize=resize;resize();requestAnimationFrame(animate);
</script></body></html>"""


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
        if not pairs:
            raise ValueError("at least one --pair is required")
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

            def system_payload(name: str) -> dict[str, Any]:
                position, rotation, distance, angle = item[name]
                return {
                    "available": available.tolist(),
                    "position": rounded_list(position[indexes], 3),
                    "rotation": rounded_list(rotation[indexes].reshape(-1, 9), 6),
                    "distance": rounded_list(distance[indexes], 3),
                    "angle": rounded_list(angle[indexes], 4),
                }

            output_pairs.append({
                "name": item["pair"]["name"],
                "limits": {"center": rounded_list(center, 3), "half": round(half, 3)},
                "pico": system_payload("pico"), "nokov": system_payload("nokov"),
            })
        payload = {
            "schema": "pico_tracker_nokov_initial_local_overlay_3d_interactive_v1",
            "session_dir": str(session), "sync_json": str(sync_path),
            "sync_status": sync_status,
            "nokov_rigid_body_csv": (
                str(args.nokov_rigid_body_csv.resolve()) if args.nokov_rigid_body_csv else
                str(session / "nokov" / "nokov_rigid_bodies.csv")
            ),
            "sample_hz": args.sample_hz, "duration_s": float(grid[-1]),
            "pose_axis_length_mm": args.pose_axis_length_mm,
            "time": rounded_list(grid, 4), "pairs": output_pairs,
            "important": (
                "PICO and NOKOV are overlaid after independently setting their initial "
                "Tracker/rigid frames to identity. Directional overlay assumes their body "
                "axes represent the same physical directions; scalar magnitudes do not."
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
            "interaction": (
                "single-scene PICO/NOKOV overlay; pair selector; orbit, pan, zoom; "
                "view presets; synchronized play/pause and timeline"
            ),
            "important": payload["important"],
        }
        output.with_suffix(".json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        print(f"[FAIL] cannot prepare interactive overlay: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
