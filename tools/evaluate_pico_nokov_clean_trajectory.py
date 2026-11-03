#!/usr/bin/env python3
"""Export dense, cleaned right-Tracker trajectories from a frozen block-fit model.

Consumes the fresh-raw calibration report and its native reconstruction archive.
No parameters are fitted here and no samples are selected by comparison error.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import hashlib
import html
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/nokov_clean_trajectory_mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from scipy.spatial.transform import Rotation, Slerp

from pico_tracker_validation_core import metric_summary, pose_errors
from tcp_calibration_io import DEFAULT_QUALITY, grow_bad, load_pico


def aligned_poses(native_t, native_poses, native_good, targets, guard_s=.15, max_gap_s=.05):
    """Interpolate adjacent trusted native frames only; return invalid rows as NaN."""
    if np.any(np.diff(native_t) <= 0):
        raise ValueError('Native reconstruction timestamps must be strictly increasing')
    right = np.clip(np.searchsorted(native_t, targets), 1, len(native_t)-1)
    left = right-1
    bad = grow_bad(np.rint(native_t*1e9).astype(np.int64), ~native_good, guard_s)
    valid = ((targets >= native_t[0]) & (targets <= native_t[-1])
             & ~bad[left] & ~bad[right]
             & (native_t[right]-native_t[left] <= max_gap_s))
    result = np.full((len(targets), 4, 4), np.nan)
    if valid.any():
        ids = np.flatnonzero(valid)
        alpha = (targets[ids]-native_t[left[ids]])/(native_t[right[ids]]-native_t[left[ids]])
        result[ids] = np.eye(4)
        result[ids, :3, 3] = ((1-alpha[:, None])*native_poses[left[ids], :3, 3]
                                     + alpha[:, None]*native_poses[right[ids], :3, 3])
        result[ids, :3, :3] = Slerp(native_t, Rotation.from_matrix(native_poses[:, :3, :3]))(targets[ids]).as_matrix()
    return result, valid, native_t[right]-native_t[left]


def motion_support(time, good, poses, query_host_s):
    """Select 2 s NOKOV motion blocks using the pre-existing excitation rule."""
    active = np.zeros(len(query_host_s), dtype=bool)
    for block in np.unique(np.floor(query_host_s/2).astype(int)):
        ids = np.flatnonzero(good & (time >= 2*block) & (time < 2*block+2))
        if len(ids) < 20:
            continue
        angle = np.degrees(Rotation.from_matrix(
            poses[ids[0], :3, :3].T @ poses[ids, :3, :3]).magnitude())
        span = np.linalg.norm(np.ptp(poses[ids, :3, 3], axis=0))*1000
        if np.percentile(angle, 95) >= 5 and span >= 10:
            active |= np.floor(query_host_s/2).astype(int) == block
    return active


def folds(time):
    interior = (time % 8 >= .5) & (time % 8 < 7.5)
    return np.where(~interior, 'guard', np.where((time//8).astype(int) % 2 == 0, 'train', 'heldout'))


def summary_metrics(position_mm, rotation_deg, mask):
    if not mask.any():
        return {'count': 0}
    return {'count': int(mask.sum()), 'position_mm': metric_summary(position_mm[mask]),
            'rotation_deg': metric_summary(rotation_deg[mask])}


def segments(time, mask, max_gap=.05):
    ids = np.flatnonzero(mask)
    if not len(ids):
        return []
    split = (np.diff(ids) > 1) | (np.diff(time[ids]) > max_gap)
    return np.split(ids, np.flatnonzero(split)+1)


def disconnected(time, values, mask):
    """Insert real plot breaks at rejected rows and long device-time gaps."""
    times, points = [], []
    for ids in segments(time, mask):
        times.extend(time[ids].tolist()+[None])
        points.extend(values[ids].tolist()+[None])
    return times, points


def process(session, report, archive, trim_s):
    name = session.name
    get = lambda key: archive[name+'__'+key]
    p = load_pico(session/'pico/pico_tracker_poses.csv', report['tracker_serial'], DEFAULT_QUALITY, 'right')
    if not np.allclose(p.matrices, get('pico_poses'), atol=1e-12, rtol=0):
        raise ValueError(f'{name}: PICO reconstruction archive differs from raw input')
    raw_n = []
    with (session/'nokov/nokov_rigid_bodies.csv').open(encoding='utf-8-sig', newline='') as stream:
        raw_n = [row for row in csv.DictReader(stream) if row['rigid_body_name'] == report['nokov_rigid_body']]
    nhost = np.array([int(r['receive_perf_ns']) for r in raw_n], dtype=np.int64)
    nt, native, good = get('native_t'), get('native_poses'), get('native_good')
    if len(raw_n) != len(nt):
        raise ValueError(f'{name}: native archive row count mismatch')
    model = report['heldout_block_fit']
    delay = float(model['residual_time_offsets_s'][name])
    world = np.asarray(model['worlds'][name]['matrix'])
    mount = np.asarray(model['T_body_tracker']['matrix'])
    targets = get('pico_prior_t')+delay
    nokov_body, native_valid, gap = aligned_poses(nt, native, good, targets)
    truth, predicted = nokov_body @ mount, world @ p.matrices
    device_s = (p.device_ns-p.device_ns[0])*1e-9
    host_s = (p.host_ns-p.host_ns[0])*1e-9
    n_host_s = (nhost-p.host_ns[0])*1e-9
    active = motion_support(n_host_s, good, native, host_s)
    a = report['data_quality'][name]['host_clock']['a_host']
    b = report['data_quality'][name]['host_clock']['b_host_s']
    np.testing.assert_allclose(a*device_s+b, get('pico_prior_t'), atol=1e-9, rtol=0)
    lo, hi = max(0., (nt[0]-b-delay)/a), min(device_s[-1], (nt[-1]-b-delay)/a)
    middle = (device_s >= lo+trim_s) & (device_s <= hi-trim_s)
    clean = p.good & native_valid & middle
    selected = clean & active
    if selected.sum() < 30:
        raise ValueError(f'{name}: fewer than 30 clean moving frames')
    fold = folds(host_s)
    heldout = selected & (fold == 'heldout')
    error_xyz = (predicted[:, :3, 3]-truth[:, :3, 3])*1000
    ep, er = np.full(len(device_s), np.nan), np.full(len(device_s), np.nan)
    ep[native_valid], er[native_valid] = pose_errors(truth[native_valid], predicted[native_valid])
    ep *= 1000
    er = np.degrees(er)
    # Reproduce the prior sparse held-out metrics before reporting dense results.
    ids = get('validation')
    check_truth = np.repeat(np.eye(4)[None], len(ids), axis=0)
    check_truth[:, :3, :3] = Slerp(nt, Rotation.from_matrix(native[:, :3, :3]))(targets[ids]).as_matrix()
    check_truth[:, :3, 3] = np.column_stack([np.interp(targets[ids], nt, native[:, k, 3]) for k in range(3)])
    cp, cr = pose_errors(check_truth @ mount, predicted[ids])
    old = report['heldout_block_metrics'][name]
    for current, saved in [(metric_summary(cp, 1000), old['position_mm']),
                           (metric_summary(cr, 180/np.pi), old['rotation_deg'])]:
        for key in ('rms', 'p95', 'median'):
            if not np.isclose(current[key], saved[key], atol=1e-7, rtol=0):
                raise ValueError(f'{name}: frozen-model metric reproduction failed: {key}')
    reasons = []
    for i in range(len(device_s)):
        why = sorted(p.reasons[i])
        if not native_valid[i]: why.append('untrusted_nokov_bracket_or_gap')
        if not middle[i]: why.append('outside_trimmed_common_interval')
        if not active[i]: why.append('outside_nokov_motion_blocks')
        reasons.append(';'.join(why))
    counts = Counter(reason for row in reasons for reason in row.split(';') if reason)
    record = {'session': name, 'raw_pico_frames': len(device_s), 'clean_middle_frames': int(clean.sum()),
              'clean_motion_frames': int(selected.sum()), 'heldout_motion_frames': int(heldout.sum()),
              'trimmed_common_device_interval_s': [lo+trim_s, hi-trim_s],
              'retained_motion_intervals_device_s': [[float(device_s[s[0]]), float(device_s[s[-1]])]
                                                    for s in segments(device_s, selected)],
              'time_mapping': {'equation': 'nokov_relative_s = a * pico_device_relative_s + b_host_s + delay_s',
                               'a': a, 'b_host_s': b, 'delay_s': delay,
                               'pico_origin_ns': int(p.device_ns[0]),
                               'nokov_origin_raw_ms': int(raw_n[0]['device_timestamp_raw'])},
              'full_clean_motion': summary_metrics(ep, er, selected),
              'heldout_clean_motion': summary_metrics(ep, er, heldout),
              'exclusion_counts_nonexclusive': dict(counts), 'original_sparse_metrics_reproduced': True}
    return dict(time=device_s, host_time=host_s, pico=p, truth=truth, predicted=predicted,
                error_xyz=error_xyz, ep=ep, er=er, selected=selected, clean=clean,
                heldout=heldout, fold=fold, reasons=reasons, gap=gap, targets=targets, record=record)


def write_frames(path, d):
    fields = ['pico_device_relative_s', 'host_relative_s', 'pico_timestamp_ns', 'nokov_target_relative_s',
              'included', 'fold', 'exclusion_reasons', 'nokov_bracket_gap_ms']
    fields += [f'{source}_{axis}_mm' for source in ('pico', 'nokov', 'error') for axis in 'xyz']
    fields += ['position_error_mm', 'rotation_error_deg']
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for i, time in enumerate(d['time']):
            row = dict(zip(fields[:8], [time, d['host_time'][i], int(d['pico'].device_ns[i]), d['targets'][i],
                                        int(d['selected'][i]), d['fold'][i], d['reasons'][i], d['gap'][i]*1000]))
            # Rejected rows retain their time/reason, but carry no comparison values.
            if d['selected'][i]:
                for source, values in [('pico', d['predicted'][:, :3, 3]*1000),
                                       ('nokov', d['truth'][:, :3, 3]*1000), ('error', d['error_xyz'])]:
                    row.update({f'{source}_{axis}_mm': float(values[i, k]) for k, axis in enumerate('xyz')})
                row.update(position_error_mm=float(d['ep'][i]), rotation_error_deg=float(d['er'][i]))
            writer.writerow(row)


def interactive_plot(d, path):
    fig = make_subplots(rows=4, cols=2, specs=[[{'type': 'scene', 'rowspan': 2}, {}], [None, {}], [{}, {}], [{}, {}]],
                        subplot_titles=['3D trajectory at Tracker origin', '3D position error (mm)',
                                        'Rotation error (deg)', 'X (mm)', 'Y (mm)', 'Z (mm)', 'XYZ error (mm)'],
                        vertical_spacing=.07)
    mask, time = d['selected'], d['time']
    origin = d['truth'][np.flatnonzero(mask)[0], :3, 3]
    colors = [('NOKOV', d['truth'], '#008b8b'), ('PICO', d['predicted'], '#ed8936')]
    for label, poses, color in colors:
        xyz = (poses[:, :3, 3]-origin)*1000
        _, points = disconnected(time, xyz, mask)
        v = np.array([p if p is not None else [np.nan]*3 for p in points])
        fig.add_trace(go.Scatter3d(x=v[:, 0], y=v[:, 1], z=v[:, 2], mode='lines', name=label,
                                  line=dict(color=color, width=4), connectgaps=False), row=1, col=1)
        for k, (row, col) in enumerate([(3, 1), (3, 2), (4, 1)]):
            t, values = disconnected(time, xyz[:, k], mask)
            fig.add_trace(go.Scatter(x=t, y=values, name=label, legendgroup=label, showlegend=False,
                                    line=dict(color=color), connectgaps=False), row=row, col=col)
    for values, row, color in [(d['ep'], 1, '#c53030'), (d['er'], 2, '#805ad5')]:
        t, v = disconnected(time, values, mask)
        fig.add_trace(go.Scatter(x=t, y=v, mode='lines', line=dict(color=color), showlegend=False), row=row, col=2)
        t, v = disconnected(time, values, d['heldout'])
        fig.add_trace(go.Scatter(x=t, y=v, mode='markers', marker=dict(color='#15803d', size=4),
                                name='Held-out frames', showlegend=row == 1), row=row, col=2)
    for k, color in enumerate(['#dc2626', '#16a34a', '#2563eb']):
        t, v = disconnected(time, d['error_xyz'][:, k], mask)
        fig.add_trace(go.Scatter(x=t, y=v, name='error '+ 'XYZ'[k], line=dict(color=color)), row=4, col=2)
    fig.update_scenes(aspectmode='data', xaxis_title='X (mm)', yaxis_title='Y (mm)', zaxis_title='Z (mm)')
    fig.update_xaxes(title_text='PICO device time from first sample (s)', matches='x')
    fig.update_layout(height=1100, title=d['record']['session']+' — clean synchronized right Tracker',
                      template='plotly_white', margin=dict(t=95), hovermode='x unified')
    note = ('<p>Green points: held-out 8 s blocks; other retained points: training blocks / edge guards. '
            'Time, world alignment and mount are frozen from training blocks. '
            'NOKOV has been transformed to the same Tracker origin. Gaps remain empty. '
            'XYZ positions share one display offset; neither trajectory is independently zeroed.</p>')
    page = fig.to_html(full_html=True, include_plotlyjs=True)
    path.write_text(page.replace('<body>', '<body>'+note), encoding='utf-8')


def overview(datasets, path):
    fig = plt.figure(figsize=(17, 4*len(datasets)))
    for row, d in enumerate(datasets):
        scene = fig.add_subplot(len(datasets), 3, 3*row+1, projection='3d')
        ep = fig.add_subplot(len(datasets), 3, 3*row+2)
        er = fig.add_subplot(len(datasets), 3, 3*row+3, sharex=ep)
        origin = d['truth'][np.flatnonzero(d['selected'])[0], :3, 3]
        for label, values, color in [('NOKOV', d['truth'], '#008b8b'), ('PICO', d['predicted'], '#ed8936')]:
            xyz = (values[:, :3, 3]-origin)*1000
            for index, ids in enumerate(segments(d['time'], d['selected'])):
                scene.plot(*xyz[ids].T, color=color, lw=1.2, label=label if index == 0 else None)
        scene.set(xlabel='X (mm)', ylabel='Y (mm)', zlabel='Z (mm)', title=d['record']['session'][-3:]+' right Tracker')
        scene.legend(fontsize=8)
        for axis, values, title in [(ep, d['ep'], '3D position error (mm)'), (er, d['er'], 'Rotation error (deg)')]:
            t, v = disconnected(d['time'], values, d['selected'])
            axis.plot(t, v, color='#64748b', lw=1, label='Clean moving frames')
            axis.scatter(d['time'][d['heldout']], values[d['heldout']], s=5, color='#15803d', label='Held-out')
            axis.set(title=title, xlabel='PICO device time (s)')
            axis.grid(alpha=.2)
            axis.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration-dir', type=Path, required=True)
    parser.add_argument('--session-dir', type=Path, action='append')
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--trim-s', type=float, default=.5)
    args = parser.parse_args()
    if args.trim_s < 0 or not np.isfinite(args.trim_s):
        parser.error('--trim-s must be finite and nonnegative')
    root = args.calibration_dir.resolve()
    report_path, cache_path = root/'result.json', root/'native_reconstructions.npz'
    report = json.loads(report_path.read_text())
    if report['schema'] != 'pico_nokov_fresh_raw_multisession_v1':
        raise ValueError('Expected a fresh-raw multisession calibration report')
    if report['side'] != 'right':
        raise ValueError('Only the calibrated right Tracker is supported')
    sessions = [p.resolve() for p in args.session_dir] if args.session_dir else [Path(p) for p in report['sessions']]
    for session in sessions:
        if str(session) not in report['sessions']:
            raise ValueError(f'{session}: not present in calibration report')
        for rel in ['nokov/nokov_rigid_bodies.csv', 'nokov/nokov_rigid_body_markers.csv', 'pico/pico_tracker_poses.csv']:
            path = session/rel
            if hashlib.sha256(path.read_bytes()).hexdigest() != report['source_sha256'].get(str(path)):
                raise ValueError(f'Source hash mismatch: {path}')
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    with np.load(cache_path, allow_pickle=False) as archive:
        datasets = [process(session, report, archive, args.trim_s) for session in sessions]
    lines = ['# 右 Tracker：中间干净运动段的同步误差轨迹', '',
             '使用训练块求出的固定时钟、残余时延、世界对齐和安装外参，逐帧比较同一个 Tracker 定位原点。',
             'NOKOV Marker 几何重建与清洗沿用当前布局；不使用误差大小筛选，不平滑误差，也不跨异常段补线。',
             f'共同录制区间首尾各去掉 {args.trim_s:g} 秒（可用 --trim-s 调整）；运动段按 NOKOV 每 2 秒窗口的旋转 P95 ≥ 5° 且位置跨度 ≥ 10 mm 筛选。',
             'NOKOV 相邻原始帧都须有效，坏帧周围保护 0.15 秒，插值间隔不超过 50 ms；PICO 使用原标定的状态、重复、过期和跳变筛选。',
             '位置误差为 ||trans(Y P(t)) − trans(N(a t+b+delay) X)||；旋转误差为两者相对旋转的角度。',
             '绿色点为奇数 8 秒留出块（边界各保护 0.5 秒），没有参与参数拟合。灰线包含训练块及块边界，只用于展示。',
             '这里的时间配准由训练段位姿联合拟合得到；没有独立时间同步验收结论。外参同样由 PICO 数据拟合，因此这是留出轨迹一致性验证。', '',
             '| 组 | 干净运动帧 | 留出帧 | 留出位置 RMS / P95 (mm) | 留出旋转 RMS / P95 (°) | 残余时延 (ms) | 图表 |',
             '|---|---:|---:|---:|---:|---:|---|']
    for d in datasets:
        short = d['record']['session'][-3:]
        write_frames(out/f'{short}_frame_metrics.csv', d)
        interactive_plot(d, out/f'{short}_trajectory.html')
        v = d['record']['heldout_clean_motion']
        if not v['count']:
            raise ValueError(f'{short}: no clean held-out frames')
        p, r = v['position_mm'], v['rotation_deg']
        lines.append(f"| {short} | {d['record']['clean_motion_frames']} | {v['count']} | {p['rms']:.3f} / {p['p95']:.3f} | {r['rms']:.3f} / {r['p95']:.3f} | {d['record']['time_mapping']['delay_s']*1000:.3f} | [交互轨迹]({short}_trajectory.html) |")
        print(short, 'clean / heldout', d['record']['clean_motion_frames'], v['count'],
              'heldout position RMS / P95 mm', round(p['rms'], 3), round(p['p95'], 3), flush=True)
    overview(datasets, out/'overview.png')
    lines += ['', '![四组轨迹与误差](overview.png)', '',
              '每组 CSV 保留所有 PICO 原始时刻、采用标记与剔除原因。未采用行的误差列为空；没有把缺失当作零误差。',
              '当前输出使用完整采样率；与原标定报告约 10 Hz 的稀疏留出帧统计不同，原统计已单独复算验证一致。', '',
              '复现：', '```bash', f'python3 tools/{Path(__file__).name} \\',
              f'  --calibration-dir {root} \\', f'  --output-dir {out}', '```']
    (out/'report.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')
    result = {'schema': 'pico_nokov_clean_trajectory_v1', 'status': 'heldout_consistency_diagnostic',
              'calibration_status': report['status'], 'parameter_model': 'heldout_block_fit',
              'parameters_refitted': False, 'residual_based_selection': False, 'error_smoothing': False,
              'trim_s': args.trim_s, 'sessions': [d['record'] for d in datasets],
              'source_sha256': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in (report_path, cache_path)},
              'raw_source_hashes_verified': True}
    (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    links = ''.join(f'<li><a href="{d["record"]["session"][-3:]}_trajectory.html">{html.escape(d["record"]["session"])}：三维轨迹与逐帧误差</a></li>' for d in datasets)
    (out/'index.html').write_text('<!doctype html><html lang="zh"><meta charset="utf-8"><title>右 Tracker 同步轨迹对比</title><body style="font:16px sans-serif;margin:32px"><h1>右 Tracker：干净运动段轨迹对比</h1><p>绿色为留出验证点。异常段保留为空缺；图表可旋转、缩放并悬停查看。</p><ul>'+links+'</ul><img src="overview.png" style="max-width:100%"></body></html>', encoding='utf-8')
    print('Report:', out/'report.md')


if __name__ == '__main__':
    main()
