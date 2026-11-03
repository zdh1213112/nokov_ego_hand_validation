#!/usr/bin/env python3
"""Continuous raw diagnostic playback with the original fitted transforms frozen."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_pico_nokov_clean_trajectory import aligned_poses
from pico_tracker_validation_core import pose_errors
from render_pico_clean_trajectory_animation import load, render
from tcp_calibration_io import DEFAULT_QUALITY, load_pico, pose_stream, read_csv


def prepare(session, cal, cache, metrics):
    name = session.name
    p = load_pico(session/'pico/pico_tracker_poses.csv', cal['tracker_serial'], DEFAULT_QUALITY, 'right')
    raw_rows = [r for r in read_csv(session/'nokov/nokov_rigid_bodies.csv') if r['rigid_body_name'] == cal['nokov_rigid_body']]
    raw_n = pose_stream(raw_rows, False, DEFAULT_QUALITY)
    clock = cal['data_quality'][name]['host_clock']
    model = cal['heldout_block_fit']
    t = (p.device_ns-p.device_ns[0])*1e-9
    targets = clock['a_host']*t+clock['b_host_s']+model['residual_time_offsets_s'][name]
    get = lambda key: cache[name+'__'+key]
    np.testing.assert_allclose(p.matrices, get('pico_poses'), atol=1e-12, rtol=0)
    canonical = next(r for r in cal['template_consistency'] if r['session'] == name)
    c = np.array(canonical['T_native_sdk_body_reference_body']['matrix'])
    x = np.array(model['T_body_tracker']['matrix'])
    y = np.array(model['worlds'][name]['matrix'])
    invalid = {'invalid_numeric_or_timestamp', 'invalid_pose'}
    numeric_p = np.array([not (reason & invalid) for reason in p.reasons])
    numeric_n = np.array([not (reason & invalid) for reason in raw_n.reasons])
    native_t = get('native_t')
    numeric_n &= np.r_[True, np.diff(native_t) > 0]
    raw_pose, raw_valid, _ = aligned_poses(native_t[numeric_n], (raw_n.matrices @ c)[numeric_n],
                                          np.ones(numeric_n.sum(), bool), targets, guard_s=0)
    clean_pose, trusted, _ = aligned_poses(native_t, get('native_poses'), get('native_good'), targets)
    reference = raw_pose @ x
    reference[trusted] = (clean_pose @ x)[trusted]
    valid_n = raw_valid | trusted
    predicted = y @ p.matrices
    predicted[~numeric_p] = np.nan
    reference[~valid_n] = np.nan
    paired = numeric_p & valid_n
    ep, er = np.full(len(t), np.nan), np.full(len(t), np.nan)
    ep[paired], er[paired] = pose_errors(reference[paired], predicted[paired])
    ep *= 1000
    er = np.degrees(er)
    old = load(metrics)
    # Clean coordinates must exactly reproduce the earlier export, despite adding raw support.
    np.testing.assert_allclose(ep[old['keep']], old['ep'][old['keep']], atol=1e-8, rtol=0)
    origin = old['origin']
    return dict(time=t, keep=paired, p=predicted[:, :3, 3]*1000-origin,
                n=reference[:, :3, 3]*1000-origin, ep=ep, er=er, fold=old['fold'], origin=origin,
                full_recording=True, clean=old['keep'], pico_quality=p.good, nokov_quality=trusted,
                source_numeric_p=numeric_p, source_numeric_n=valid_n)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--calibration-dir', type=Path, required=True)
    ap.add_argument('--trajectory-dir', type=Path, required=True)
    ap.add_argument('--fps', type=int, default=15)
    args = ap.parse_args()
    root, source = args.trajectory_dir.resolve(), args.calibration_dir.resolve()
    out = root/'full_recording_animations'
    out.mkdir(exist_ok=True)
    cal = json.loads((source/'result.json').read_text())
    results = []
    with np.load(source/'native_reconstructions.npz', allow_pickle=False) as cache:
        for session_path in cal['sessions']:
            session = Path(session_path)
            metrics = root/(session.name[-3:]+'_frame_metrics.csv')
            for rel in ('nokov/nokov_rigid_bodies.csv', 'pico/pico_tracker_poses.csv'):
                path = session/rel
                if hashlib.sha256(path.read_bytes()).hexdigest() != cal['source_sha256'][str(path)]:
                    raise ValueError(f'Source changed: {path}')
            data = prepare(session, cal, cache, metrics)
            print(session.name, 'full paired / all', data['keep'].sum(), len(data['time']), flush=True)
            result = render(metrics, out, args.fps, 1., data=data)
            result.update(raw_frames=len(data['time']), paired_raw_diagnostic_frames=int(data['keep'].sum()),
                          clean_motion_frames=int(data['clean'].sum()),
                          full_source_duration_s=float(data['time'][-1]-data['time'][0]),
                          original_clean_statistics_unchanged=True,
                          raw_nokov_fallback='Native SDK pose transformed into the canonical seven-marker body frame',
                          trusted_nokov='Marker-reconstructed pose with the existing quality guard')
            results.append(result)
    (out/'manifest.json').write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n')
    cards = ''.join(f'<section><h2>{r["session"]} · 完整 {r["full_source_duration_s"]:.1f} 秒</h2><video controls loop muted playsinline preload="metadata" src="{r["mp4"]}" poster="{r["session"]}_preview.png"></video><p><a href="{r["gif"]}">完整循环 GIF</a> · <a href="{r["mp4"]}">完整视频</a></p></section>' for r in results)
    page = '<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>完整时间轨迹播放</title><style>body{font:16px sans-serif;background:#f1f5f9;color:#0f172a;margin:24px}main{max-width:1120px;margin:auto}section{background:white;padding:18px;margin:24px 0;border-radius:12px}video{width:100%}a{color:#0369a1}</style><main><h1>六组右 Tracker：完整时间播放</h1><p>原速播放整段录制，不跳过低质量区间。橙/青为 PICO/NOKOV；紫色提示 PICO 状态或质量保护，灰色为未经 Marker 质量验证的 NOKOV 原始 SDK 诊断位姿。缺测时明确显示，时间继续前进。</p><p>使用原来冻结的世界、安装与时间配准；可信段沿用原 Marker 重建结果，其他区间用同一参考坐标下的原始 SDK 位姿供观察。原来的干净运动误差统计保持不变。视频为 15 帧/秒，GIF 为较低帧率预览。</p>'+cards+'</main></html>'
    (out/'index.html').write_text(page, encoding='utf-8')
    print('Full recording gallery:', out/'index.html', flush=True)


if __name__ == '__main__':
    main()
