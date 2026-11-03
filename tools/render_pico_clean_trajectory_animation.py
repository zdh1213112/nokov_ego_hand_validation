#!/usr/bin/env python3
"""Animate the exact aligned CSV coordinates; preserve rejected trajectory gaps."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess

os.environ.setdefault('MPLCONFIGDIR', '/tmp/nokov_clean_trajectory_mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

from evaluate_pico_nokov_clean_trajectory import segments

PICO, NOKOV, ERROR = '#ed8936', '#008b8b', '#d62828'


def load(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))
    time = np.array([float(r['pico_device_relative_s']) for r in rows])
    keep = np.array([r['included'] == '1' for r in rows])
    def values(prefix):
        result = np.full((len(rows), 3), np.nan)
        result[keep] = [[float(rows[i][f'{prefix}_{a}_mm']) for a in 'xyz'] for i in np.flatnonzero(keep)]
        return result
    p, n = values('pico'), values('nokov')
    ep = np.array([float(r['position_error_mm']) if r['position_error_mm'] else np.nan for r in rows])
    er = np.array([float(r['rotation_error_deg']) if r['rotation_error_deg'] else np.nan for r in rows])
    np.testing.assert_allclose(np.linalg.norm(p[keep]-n[keep], axis=1), ep[keep], atol=1e-9)
    origin = n[np.flatnonzero(keep)[0]].copy()
    return dict(time=time, keep=keep, p=p-origin, n=n-origin, ep=ep, er=er,
                fold=[r['fold'] for r in rows], origin=origin)


def timeline(time, keep, fps, speed):
    result, pieces = [], segments(time, keep)
    for number, ids in enumerate(pieces):
        if number:
            result.extend([(None, number, [])]*max(2, round(fps*.25)))
        grid = np.arange(time[ids[0]], time[ids[-1]]+.5*speed/fps, speed/fps)
        local = np.clip(np.searchsorted(time[ids], grid), 0, len(ids)-1)
        previous = np.maximum(local-1, 0)
        local = np.where(np.abs(time[ids[previous]]-grid) <= np.abs(time[ids[local]]-grid), previous, local)
        sampled = ids[local].tolist()
        if not sampled or sampled[-1] != ids[-1]:
            sampled.append(int(ids[-1]))
        if len(sampled) == 1:
            sampled *= 2
        for index in sampled:
            trail = ids[(ids <= index) & (time[ids] >= time[index]-1.0)]
            result.append((index, number, trail))
    return result, pieces


def render(path, out, fps, speed, data=None):
    name = path.name.split('_')[0]
    d = load(path) if data is None else data
    full = d.get('full_recording', False)
    if full:
        frame_times = np.arange(d['time'][0], d['time'][-1]+.00001, speed/fps)
        frames = []
        for t in frame_times:
            i = int(np.clip(np.searchsorted(d['time'], t), 0, len(d['time'])-1))
            if i and abs(d['time'][i-1]-t) < abs(d['time'][i]-t): i -= 1
            index = i if abs(d['time'][i]-t) <= .05 else None
            trail = np.flatnonzero((d['time'] <= t) & (d['time'] >= t-1.5))
            frames.append((index, 0, trail))
        pieces = segments(d['time'], d['keep'])
    else:
        frames, pieces = timeline(d['time'], d['keep'], fps, speed)
    plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'axes.unicode_minus': False, 'font.size': 10})
    fig = plt.figure(figsize=(10.4, 6.8), dpi=100, facecolor='white')
    scene = fig.add_axes([.01, .13, .65, .76], projection='3d')
    xy = fig.add_axes([.73, .56, .23, .29])
    xz = fig.add_axes([.73, .16, .23, .29])
    fig.suptitle(f'{name} 右 Tracker：PICO 与 NOKOV 同步轨迹', fontsize=16, y=.985)
    fig.text(.04, .925, '橙 PICO / 青 NOKOV；紫 PICO 状态警示 / 灰 NOKOV 原始诊断' if full else '橙色 PICO  ●    青色 NOKOV  ×    红线：同一时刻的位置误差', fontsize=10 if full else 11)
    fig.text(.04, .045, f'{speed:g} 倍速 · 完整时间连续播放 · 原始低质量数据仅供观察，缺测明确显示' if full else f'约 {speed:g} 倍速 · 仅播放干净片段，缺口跳过 · 直接使用已计算的坐标，保留实际偏差', fontsize=10, color='#475569')
    fig.text(.72, .9, '当前位置偏差投影（毫米）', fontsize=11)
    scene.set(xlabel='X (mm)', ylabel='Y (mm)', zlabel='Z (mm)')
    scene.view_init(elev=22, azim=-58)
    points = np.vstack([d['p'][d['keep']], d['n'][d['keep']]])
    low, high = points.min(axis=0), points.max(axis=0)
    center, half = (low+high)/2, max(float(np.max(high-low))*.57, 20.)
    scene.set_xlim(center[0]-half, center[0]+half)
    scene.set_ylim(center[1]-half, center[1]+half)
    scene.set_zlim(center[2]-half, center[2]+half)
    scene.set_box_aspect((1, 1, 1))
    for ids in pieces:
        scene.plot(*d['p'][ids].T, color=PICO, lw=.8, alpha=.16)
        scene.plot(*d['n'][ids].T, color=NOKOV, lw=.8, alpha=.16)
    p_trail, = scene.plot([], [], [], color=PICO, lw=2.8, animated=True)
    n_trail, = scene.plot([], [], [], color=NOKOV, lw=2.8, animated=True)
    p_point, = scene.plot([], [], [], color=PICO, marker='o', markersize=7, ls='None', animated=True)
    n_point, = scene.plot([], [], [], color=NOKOV, marker='x', mew=2.5, markersize=9, ls='None', animated=True)
    connector, = scene.plot([], [], [], color=ERROR, lw=2, animated=True)
    small = []
    residual_half = max(20., float(np.ceil(np.nanmax(np.abs(d['p']-d['n']))/10)*10))
    for axis, suffix in [(xy, 'Y'), (xz, 'Z')]:
        axis.set(xlim=(-residual_half, residual_half), ylim=(-residual_half, residual_half), xlabel='ΔX (mm)', ylabel=f'Δ{suffix} (mm)')
        axis.set_aspect('equal', adjustable='box')
        axis.set_xticks(np.linspace(-residual_half, residual_half, 5))
        axis.set_yticks(np.linspace(-residual_half, residual_half, 5))
        axis.axhline(0, color='#cbd5e1', lw=.8)
        axis.axvline(0, color='#cbd5e1', lw=.8)
        axis.grid(alpha=.2)
        nmark, = axis.plot([], [], marker='x', mew=2.5, color=NOKOV, ms=9, ls='None', animated=True)
        pmark, = axis.plot([], [], marker='o', color=PICO, ms=7, ls='None', animated=True)
        link, = axis.plot([], [], color=ERROR, lw=1.8, animated=True)
        small.append((nmark, pmark, link))
    status = fig.text(.04, .855, '', fontsize=11, va='top', color='#0f172a', animated=True,
                      bbox=dict(facecolor='white', alpha=.92, edgecolor='none'))
    artists = [p_trail, n_trail, p_point, n_point, connector, status]
    artists.extend(a for group in small for a in group)
    fig.canvas.draw()
    background = fig.canvas.copy_from_bbox(fig.bbox)
    width, height = fig.canvas.get_width_height()
    output_mp4, output_gif = out/f'{name}_trajectory.mp4', out/f'{name}_trajectory.gif'
    command = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-vcodec', 'rawvideo',
               '-pix_fmt', 'rgba', '-s', f'{width}x{height}', '-r', str(fps), '-i', '-',
               '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20', '-pix_fmt', 'yuv420p',
               '-movflags', '+faststart', str(output_mp4)]
    gif_frames, gif_durations, palette, poster_saved = [], [], None, False
    gif_stride = max(1, round(fps/7.5)) if full else 1
    used = []
    with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        try:
            for ordinal, (index, piece, trail) in enumerate(frames):
                fig.canvas.restore_region(background)
                if index is None:
                    for item in [p_trail, n_trail, p_point, n_point, connector]:
                        item.set_data_3d([], [], [])
                    for group in small:
                        for item in group: item.set_data([], [])
                    status.set_text(f'原始相对时间 {frame_times[ordinal]:6.2f} s\n无有效采样，时间继续播放' if full else f'跳过数据缺口 → 片段 {piece+1}/{len(pieces)}\n当前位置与误差线暂不显示')
                else:
                    used.append(int(index))
                    p, n = d['p'][index], d['n'][index]
                    e = p-n
                    p_point.set_color('#7c3aed' if full and not d['pico_quality'][index] else PICO)
                    n_point.set_color('#64748b' if full and not d['nokov_quality'][index] else NOKOV)
                    p_trail.set_data_3d(*d['p'][trail].T)
                    n_trail.set_data_3d(*d['n'][trail].T)
                    p_point.set_data_3d(*p.reshape(3, 1))
                    n_point.set_data_3d(*n.reshape(3, 1))
                    connector.set_data_3d(*np.vstack([p, n]).T)
                    for group, k in zip(small, [1, 2]):
                        group[0].set_data([0], [0])
                        group[1].set_data([e[0]], [e[k]])
                        group[2].set_data([0, e[0]], [0, e[k]])
                    role = {'heldout': '留出验证', 'train': '训练时段', 'guard': '分块边界'}[d['fold'][index]]
                    if full:
                        quality = '干净运动段 / '+role if d['clean'][index] else '原始诊断 / 不计入原误差统计'
                        value = f"当前位置差 {d['ep'][index]:5.2f} mm    旋转差 {d['er'][index]:4.2f}°" if np.isfinite(d['ep'][index]) else '无有效成对数据，当前误差不显示'
                        status.set_text(f"原始相对时间 {frame_times[ordinal]:6.2f} s  |  {quality}\n"+value)
                    else:
                        status.set_text(f"原始相对时间 {d['time'][index]:6.2f} s  |  片段 {piece+1}/{len(pieces)}  |  {role}\n"
                                        f"位置误差 {d['ep'][index]:5.2f} mm    旋转误差 {d['er'][index]:4.2f}°")
                for item in artists:
                    fig.draw_artist(item)
                rgba = np.asarray(fig.canvas.buffer_rgba())
                encoder.stdin.write(rgba.tobytes())
                picture = None
                if ordinal % gif_stride == 0 or (not poster_saved and index is not None and d['fold'][index] == 'heldout'):
                    picture = Image.fromarray(rgba, 'RGBA').convert('RGB').resize((624, 408) if full else (832, 544), getattr(Image, 'Resampling', Image).LANCZOS)
                if ordinal % gif_stride == 0:
                    if palette is None:
                        palette = picture.quantize(colors=256, method=getattr(Image, 'Quantize', Image).MEDIANCUT)
                    gif_frames.append(picture.quantize(palette=palette, dither=getattr(Image, 'Dither', Image).NONE))
                    gif_durations.append((round(min(ordinal+gif_stride, len(frames))*100/fps)-round(ordinal*100/fps))*10)
                if not poster_saved and index is not None and d['fold'][index] == 'heldout':
                    picture.save(out/f'{name}_preview.png')
                    poster_saved = True
                if ordinal and ordinal % 100 == 0:
                    print(name, ordinal, '/', len(frames), flush=True)
        finally:
            encoder.stdin.close()
        if encoder.wait() != 0:
            raise RuntimeError(f'FFmpeg failed: {output_mp4}')
    gif_frames[0].save(output_gif, save_all=True, append_images=gif_frames[1:],
                       loop=0, duration=gif_durations, optimize=True, disposal=1)
    plt.close(fig)
    result = {'session': name, 'frames': len(frames), 'fps': fps, 'video_duration_s': len(frames)/fps,
              'playback_speed_within_segments': speed, 'source_segments': len(pieces),
              'coordinate_transform_added': False, 'gap_interpolation': False,
              'timeline_mode': 'complete_recording' if full else 'clean_segments',
              'coordinate_source': str(path), 'source_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
              'sampled_csv_row_indexes': used, 'gif': output_gif.name, 'mp4': output_mp4.name,
              'common_display_origin_nokov_mm': d['origin'].tolist()}
    print(name, 'done', len(frames), 'frames', round(output_gif.stat().st_size/1e6, 2), 'MB GIF', flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trajectory-dir', type=Path, required=True)
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--playback-speed', type=float, default=.5)
    args = parser.parse_args()
    if args.fps < 1 or args.playback_speed <= 0:
        parser.error('fps and playback-speed must be positive')
    root = args.trajectory_dir.resolve()
    out = root/'animations'
    out.mkdir(exist_ok=True)
    results = [render(path, out, args.fps, args.playback_speed) for path in sorted(root.glob('*_frame_metrics.csv'))]
    (out/'manifest.json').write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n')
    cards = ''.join(f'<section><h2>{r["session"]}</h2><video controls loop muted playsinline preload="metadata" poster="{r["session"]}_preview.png" src="{r["mp4"]}"></video><p><a href="{r["gif"]}">循环 GIF 动图</a> · <a href="{r["mp4"]}">MP4 视频</a></p></section>' for r in results)
    page = '<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>右 Tracker 动态轨迹</title><style>body{font:16px sans-serif;background:#f1f5f9;color:#0f172a;margin:24px}main{max-width:1200px;margin:auto}section{background:white;border-radius:12px;padding:18px;margin:24px 0}video{display:block;width:100%;max-width:1040px}a{color:#0369a1}</style><main><h1>六组右 Tracker 动态轨迹</h1><p>橙色 PICO，青色 NOKOV，红线连接同一时刻的对应点。左侧为等比例三维轨迹；右侧为当前位置偏差的 XY / XZ 投影，单位均为毫米。</p><p>直接使用原轨迹对比的坐标与时间配对。约半速播放有效片段；缺失时段跳过并提示，画面显示原始相对时间。</p>'+cards+'</main></html>'
    (out/'index.html').write_text(page, encoding='utf-8')
    print('Animations:', out/'index.html', flush=True)


if __name__ == '__main__':
    main()
