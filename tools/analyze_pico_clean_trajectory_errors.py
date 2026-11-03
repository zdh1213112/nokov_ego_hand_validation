#!/usr/bin/env python3
"""Describe held-out trajectory errors and timing sensitivity without refitting."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/nokov_clean_trajectory_mpl')
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
from scipy.stats import spearmanr

from evaluate_pico_nokov_clean_trajectory import aligned_poses, process, segments
from pico_tracker_validation_core import metric_summary, pose_errors


def describe(d):
    keep = d['heldout']
    ep, er, xyz = d['ep'][keep], d['er'][keep], d['error_xyz'][keep]
    time = d['time'][keep]
    intervals = segments(d['time'], keep)
    covariance = np.cov(xyz, rowvar=False)
    result = {
        'session': d['record']['session'], 'heldout_frames': int(keep.sum()),
        'raw_frames': d['record']['raw_pico_frames'],
        'clean_middle_frames': d['record']['clean_middle_frames'],
        'clean_motion_frames': d['record']['clean_motion_frames'],
        'heldout_connected_duration_s': float(sum(d['time'][s[-1]]-d['time'][s[0]] for s in intervals)),
        'heldout_segments': len(intervals),
        'position_mm': metric_summary(ep), 'rotation_deg': metric_summary(er),
        'position_within_percent': {str(v): float(np.mean(ep <= v)*100) for v in (5, 10, 20)},
        'rotation_within_percent': {str(v): float(np.mean(er <= v)*100) for v in (1, 2, 3, 5)},
        'axis_mean_signed_mm': xyz.mean(axis=0).tolist(),
        'axis_std_mm': xyz.std(axis=0).tolist(),
        'axis_rms_mm': np.sqrt((xyz**2).mean(axis=0)).tolist(),
        'axis_covariance_mm2': covariance.tolist(),
        'position_peak': {'pico_device_relative_s': float(time[np.argmax(ep)]), 'mm': float(ep.max())},
        'rotation_peak': {'pico_device_relative_s': float(time[np.argmax(er)]), 'deg': float(er.max())},
        'time_position_spearman': float(spearmanr(time, ep)[0]),
    }
    events = []
    for key, values, threshold in [('position', d['ep'], 10.), ('rotation', d['er'], 3.)]:
        for ids in segments(d['time'], keep & (values > threshold)):
            events.append({'session': result['session'], 'metric': key, 'threshold': threshold,
                           'start_device_s': float(d['time'][ids[0]]), 'end_device_s': float(d['time'][ids[-1]]),
                           'frames': len(ids), 'peak': float(values[ids].max()),
                           'peak_device_s': float(d['time'][ids[np.argmax(values[ids])]])})
    result['threshold_events'] = sorted(events, key=lambda v: (v['metric'], -v['peak']))
    return result


def timing_sensitivity(d, report, archive):
    name = d['record']['session']
    native_t, poses, good = [archive[name+'__'+key] for key in ('native_t', 'native_poses', 'native_good')]
    mount = np.asarray(report['heldout_block_fit']['T_body_tracker']['matrix'])
    trials, common = {}, d['heldout'].copy()
    for ms in (-10, -5, -2, 0, 2, 5, 10):
        body, valid, _ = aligned_poses(native_t, poses, good, d['targets']+ms/1000)
        trials[ms] = body @ mount
        common &= valid
    if common.sum() < 20:
        raise ValueError(name+': too few common timing-sensitivity frames')
    rows = []
    for ms, truth in trials.items():
        ep, er = pose_errors(truth[common], d['predicted'][common])
        rows.append({'shift_ms': ms, 'frames': int(common.sum()),
                     'position_mm': metric_summary(ep, 1000), 'rotation_deg': metric_summary(er, 180/np.pi)})
    # Host-only versus refined timing, compared on exactly the same held-out rows.
    delay = d['record']['time_mapping']['delay_s']
    host_body, host_valid, _ = aligned_poses(native_t, poses, good, d['targets']-delay)
    host_common = d['heldout'] & host_valid
    host = {'frames': int(host_common.sum())}
    for label, truth in [('host_clock_only', host_body @ mount), ('refined_timing', d['truth'])]:
        ep, er = pose_errors(truth[host_common], d['predicted'][host_common])
        host[label] = {'position_mm': metric_summary(ep, 1000), 'rotation_deg': metric_summary(er, 180/np.pi)}
    # Decompose error parallel/perpendicular to NOKOV velocity. Central difference
    # uses trusted neighboring poses; the faster-motion threshold avoids division by zero.
    plus, vp, _ = aligned_poses(native_t, poses, good, d['targets']+.005)
    minus, vm, _ = aligned_poses(native_t, poses, good, d['targets']-.005)
    plus, minus = plus @ mount, minus @ mount
    velocity = (plus[:, :3, 3]-minus[:, :3, 3])/.01
    speed = np.linalg.norm(velocity, axis=1)
    rotation_speed = np.full(len(speed), np.nan)
    valid = d['heldout'] & vp & vm
    rotation_speed[valid] = np.degrees(Rotation.from_matrix(
        np.swapaxes(minus[valid, :3, :3], 1, 2) @ plus[valid, :3, :3]).magnitude())/.01
    motion = valid & (speed >= .05)
    direction = velocity[motion]/speed[motion, None]
    e = d['error_xyz'][motion]
    parallel = np.sum(e*direction, axis=1)
    perpendicular = np.linalg.norm(e-parallel[:, None]*direction, axis=1)
    # Scalar equivalent time is descriptive only; it never changes exported alignment.
    equivalent_ms = parallel/speed[motion]
    decomposition = {'frames': int(motion.sum()), 'minimum_speed_m_s': .05,
                     'parallel_error_mm': metric_summary(np.abs(parallel)),
                     'perpendicular_error_mm': metric_summary(perpendicular),
                     'equivalent_time_median_ms': float(np.median(equivalent_ms)),
                     'equivalent_time_iqr_ms': np.percentile(equivalent_ms, [25, 75]).tolist()}
    if valid.sum() > 10:
        decomposition.update(speed_position_spearman=float(spearmanr(speed[valid], d['ep'][valid])[0]),
                             angular_speed_rotation_spearman=float(spearmanr(rotation_speed[valid], d['er'][valid])[0]))
    diagnostic = {'fixed_support_frames': int(common.sum()), 'trials': rows,
                  'heldout_offsets_applied_to_results': False, 'host_only_comparison_fixed_spatial_model': host,
                  'velocity_decomposition': decomposition}
    return diagnostic, (speed, rotation_speed, valid)


def plots(datasets, analyses, kinematics, path):
    fig, axes = plt.subplots(2, 3, figsize=(16, 9))
    for d, a, (speed, angular_speed, valid) in zip(datasets, analyses, kinematics):
        name = a['session'][-3:]
        ep, er = np.sort(d['ep'][d['heldout']]), np.sort(d['er'][d['heldout']])
        axes[0, 0].plot(ep, np.arange(1, len(ep)+1)/len(ep)*100, label=name)
        axes[0, 1].plot(er, np.arange(1, len(er)+1)/len(er)*100, label=name)
        trials = a['timing']['trials']
        axes[0, 2].plot([r['shift_ms'] for r in trials], [r['position_mm']['rms'] for r in trials], 'o-', label=name)
        axes[1, 0].scatter(speed[valid], d['ep'][valid], s=9, alpha=.5, label=name)
        axes[1, 1].scatter(angular_speed[valid], d['er'][valid], s=9, alpha=.5, label=name)
    means = np.array([a['axis_mean_signed_mm'] for a in analyses])
    for i, axis in enumerate('XYZ'):
        axes[1, 2].bar(np.arange(len(analyses))+.23*(i-1), means[:, i], width=.23, label=axis)
    axes[1, 2].set_xticks(range(len(analyses)), [a['session'][-3:] for a in analyses])
    settings = [('Position error (mm)', 'Held-out frames (%)', 'Position-error distribution'),
                ('Rotation error (deg)', 'Held-out frames (%)', 'Rotation-error distribution'),
                ('Additional time shift (ms)', 'Position RMS (mm)', 'Fixed support; no parameter refit'),
                ('NOKOV speed (m/s)', 'Position error (mm)', 'Motion-speed association'),
                ('NOKOV angular speed (deg/s)', 'Rotation error (deg)', 'Angular-speed association'),
                ('Session', 'Signed mean error (mm)', 'NOKOV world-axis mean residual')]
    for axis, (xlabel, ylabel, title) in zip(axes.flat, settings):
        axis.set(xlabel=xlabel, ylabel=ylabel, title=title)
        axis.grid(alpha=.2)
        axis.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=170)
    plt.close(fig)


def write_report(result, out):
    pooled, sessions = result['pooled'], result['sessions']
    duration = sum(a['heldout_connected_duration_s'] for a in sessions)
    raw = sum(a['raw_frames'] for a in sessions)
    kept = sum(a['clean_motion_frames'] for a in sessions)
    worst = max(sessions, key=lambda a: a['position_mm']['rms'])
    best = min(sessions, key=lambda a: a['position_mm']['rms'])
    event_notes = []
    for a in sessions:
        events = a['threshold_events']
        for metric, unit in [('position', 'mm'), ('rotation', '°')]:
            selected = [e for e in events if e['metric'] == metric]
            if selected:
                e = max(selected, key=lambda e: e['peak'])
                event_notes.append(f"- {a['session'][-3:]} {'位置' if metric == 'position' else '旋转'}：{e['start_device_s']:.3f}～{e['end_device_s']:.3f} s，{e['frames']} 帧，峰值 {e['peak']:.3f} {unit}。")
    timing_notes = []
    for a in sessions:
        trials = {v['shift_ms']: v for v in a['timing']['trials']}
        optimum = min(trials.values(), key=lambda v: v['position_mm']['rms'])
        baseline = trials[0]['position_mm']['rms']
        change = (1-optimum['position_mm']['rms']/baseline)*100
        timing_notes.append(f"- {a['session'][-3:]}：当前位置 RMS {baseline:.3f} mm；扫描候选中 {optimum['shift_ms']:+g} ms 对应 {optimum['position_mm']['rms']:.3f} mm，降低 {change:.1f}%。这仅是留出段诊断，不作为重新选择时延的依据。")
    perpendicular = [a['timing']['velocity_decomposition']['perpendicular_error_mm']['rms'] for a in sessions]
    lines = ['# 右 Tracker 干净同步轨迹：误差分析', '',
             f"主结果使用未参与时延、世界对齐和安装外参拟合的 {pooled['frames']} 帧。位置 RMS {pooled['position_mm']['rms']:.3f} mm，P95 {pooled['position_mm']['p95']:.3f} mm；旋转 RMS {pooled['rotation_deg']['rms']:.3f}°，P95 {pooled['rotation_deg']['p95']:.3f}°。",
             f"位置误差 ≤5 / ≤10 / ≤20 mm 的比例为 {pooled['position_within_percent']['5']:.2f}% / {pooled['position_within_percent']['10']:.2f}% / {pooled['position_within_percent']['20']:.2f}%。旋转误差 ≤3° 的比例为 {pooled['rotation_within_percent']['3']:.2f}%。",
             f"{len(sessions)} 组等权合成的位置 RMS 为 {pooled['session_balanced_position_rms_mm']:.3f} mm，旋转 RMS 为 {pooled['session_balanced_rotation_rms_deg']:.3f}°；主结果按帧汇总，因各组保留帧数不同而权重不同。", '',
             '## 1. 各组留出段误差', '',
             '| 组 | 留出帧 | 位置中位数 (mm) | 位置 RMS (mm) | 位置 P95 (mm) | 位置最大值 (mm) | 旋转 RMS / P95 (°) |',
             '|---|---:|---:|---:|---:|---:|---:|']
    for a in sessions:
        p, r = a['position_mm'], a['rotation_deg']
        lines.append(f"| {a['session'][-3:]} | {a['heldout_frames']} | {p['median']:.3f} | {p['rms']:.3f} | {p['p95']:.3f} | {p['max']:.3f} | {r['rms']:.3f} / {r['p95']:.3f} |")
    lines += ['', f"{worst['session'][-3:]} 的位置 RMS 最大；{best['session'][-3:]} 的位置 RMS 最小。峰值和连续片段偏差需要结合轨迹检查。", '',
              '## 2. 误差集中片段', '',
              '以下时间均为 PICO 设备时间减首帧时间，不是墙上时间。阈值仅用于定位问题，不用于剔除误差或改变主统计。', '',
              '| 组 | 最大位置误差时刻 (s) | 最大位置误差 (mm) | 最大旋转误差时刻 (s) | 最大旋转误差 (°) |',
              '|---|---:|---:|---:|---:|']
    for a in sessions:
        p, r = a['position_peak'], a['rotation_peak']
        lines.append(f"| {a['session'][-3:]} | {p['pico_device_relative_s']:.3f} | {p['mm']:.3f} | {r['pico_device_relative_s']:.3f} | {r['deg']:.3f} |")
    lines += ['', *event_notes,
              '详细事件见 [high_error_events.csv](high_error_events.csv)。异常误差仍保留在轨迹中。', '',
              '## 3. XYZ 有符号偏差', '',
              '在 NOKOV 世界轴向中计算 PICO − NOKOV，两个系统已统一到同一个 Tracker 定位原点。', '',
              '| 组 | X 平均偏差 (mm) | Y 平均偏差 (mm) | Z 平均偏差 (mm) | X / Y / Z RMS (mm) |',
              '|---|---:|---:|---:|---:|']
    for a in sessions:
        x, y, z = a['axis_mean_signed_mm']
        rms = ' / '.join(f'{v:.3f}' for v in a['axis_rms_mm'])
        lines.append(f"| {a['session'][-3:]} | {x:+.3f} | {y:+.3f} | {z:+.3f} | {rms} |")
    lines += ['', '方向偏差可以由注册、安装残差、跟踪偏差及时间偏移共同造成，当前分析不能唯一分离其来源。',
              '各组误差随时间的关联方向并不一致，且留出运动片段短而分散；现有数据不足以得出统一的随时间增长漂移结论。', '',
              '## 4. 时间对齐敏感性', '',
              '空间参数完全冻结，将当前 NOKOV 查询时刻额外平移 −10～+10 ms。每组所有候选偏移使用同一批可信留出帧，避免因筛选帧不同造成虚假改善。',
              '此扫描仅用于诊断；没有依据留出结果重新选择时延，也没有修改主误差统计。正值表示在当前 NOKOV 配对时间基础上再向后查询。', '',
              '| 组 | 共同帧 | −10 ms RMS | −5 ms RMS | 当前 RMS | +5 ms RMS | +10 ms RMS |',
              '|---|---:|---:|---:|---:|---:|---:|']
    for a in sessions:
        t = {v['shift_ms']: v for v in a['timing']['trials']}
        values = ' | '.join(f"{t[k]['position_mm']['rms']:.3f}" for k in [-10, -5, 0, 5, 10])
        lines.append(f"| {a['session'][-3:]} | {a['timing']['fixed_support_frames']} | {values} |")
    lines += ['', *timing_notes,
              '当前残余时延来自训练段上的联合配准，不能据此宣称剩余同步误差已独立验收；也不能把全部残差归因于时间。位置和旋转的敏感性完整数值见 analysis.json。', '',
              '仅撤销当前残余时间修正、保持空间模型不变时：', '',
              '| 组 | 比较帧 | 主机映射位置 RMS (mm) | 加残余修正位置 RMS (mm) |',
              '|---|---:|---:|---:|']
    for a in sessions:
        h = a['timing']['host_only_comparison_fixed_spatial_model']
        lines.append(f"| {a['session'][-3:]} | {h['frames']} | {h['host_clock_only']['position_mm']['rms']:.3f} | {h['refined_timing']['position_mm']['rms']:.3f} |")
    lines += ['', '这项消融检查说明当前模型下残余时间修正确实影响动态比较；不是两种方案各自重新拟合后的独立精度比较。', '',
              '在速度 ≥0.05 m/s 的可信留出帧上，把位置残差分解为沿 NOKOV 速度方向和垂直速度方向：', '',
              '| 组 | 帧 | 沿速度 RMS (mm) | 垂直速度 RMS (mm) |',
              '|---|---:|---:|---:|']
    for a in sessions:
        v = a['timing']['velocity_decomposition']
        lines.append(f"| {a['session'][-3:]} | {v['frames']} | {v['parallel_error_mm']['rms']:.3f} | {v['perpendicular_error_mm']['rms']:.3f} |")
    lines += ['', f'一阶近似中，小的标量时间误差主要造成沿速度方向的位置偏差；仍存在 {min(perpendicular):.2f}～{max(perpendicular):.2f} mm 的垂直方向 RMS，因此单一小时间平移无法解释全部位置误差。曲率、加速度和空间模型误差仍可能影响该分解。', '',
              '## 5. 覆盖率及外推范围', '',
              f'{len(sessions)} 组共有 {raw} 个原始 PICO 记录时刻；通过当前清洗且位于中间运动段的 {kept} 帧，占 {kept/raw*100:.2f}%。其中 {pooled["frames"]} 帧属于留出验证块。',
              f'按同一连续片段内相邻保留帧时间差累计，留出有效时长为 {duration:.3f} s。跨缺口不累计。', '',
              '| 组 | 原始帧 | 干净中间帧 | 干净运动帧 | 留出帧 | 留出连续有效时长 (s) |',
              '|---|---:|---:|---:|---:|---:|---:|']
    for a in sessions:
        lines.append(f"| {a['session'][-3:]} | {a['raw_frames']} | {a['clean_middle_frames']} | {a['clean_motion_frames']} | {a['heldout_frames']} | {a['heldout_connected_duration_s']:.3f} |")
    lines += ['',
              '未采用帧包含静止/非激励段、PICO 状态保护、Marker 几何不可信段及其保护区等，不能把未采用比例直接叫作跟踪失败率。',
              '相邻帧具有时间相关性；556 帧不等于 556 次独立实验，不据此给出独立样本置信区间。',
              '目前结果仅适用于这些筛选后的留出运动片段。安装外参与世界/时间注册包含 PICO 拟合，结果属于轨迹一致性验证，不能直接当作整段运行或独立机械测量支持的硬件绝对定位精度。', '',
              '## 6. 独立留组结果的交叉检查', '',
              '以下来自原标定报告的稀疏留组验证：安装矩阵由其他录制估计，被留出组仅在训练块注册世界/时延，然后评价其留出块。没有在本分析中重新拟合。', '',
              '| 留出组 | 位置 P95 (mm) | 旋转 P95 (°) |',
              '|---|---:|---:|']
    for a in result['original_leave_one_recording_out_sparse']:
        v = a['heldout_odd_blocks']
        lines.append(f"| {a['heldout_session'][-3:]} | {v['position_mm']['p95']:.3f} | {v['rotation_deg']['p95']:.3f} |")
    lines += ['', '稀疏留组结果与当前完整采样率结果的支持帧及参数来源不同，应分别解读。', '',
              '## 7. 下一步排查依据', '',
              f"优先复核 {worst['session'][-3:]} 的连续位置偏差以及事件表中的峰值片段，并结合时间敏感性检查。需要保存未经改写的原始流与当前固定参数，以便排查动态时间偏移、PICO 跟踪行为和安装/世界配准各自的贡献。",
              '若进一步按留出片段调整时延或外参，这些片段就转为调参数据，需要另留新录制用于验证。', '',
              '![分布、时间敏感性与轴向偏差](diagnostics.png)', '',
              '[原始轨迹入口](../index.html) · [机器可读分析](analysis.json) · [高误差事件](high_error_events.csv)', '',
              f"复现：`python3 tools/analyze_pico_clean_trajectory_errors.py --calibration-dir {result.get('calibration_dir', 'CALIBRATION_DIR')} --trajectory-dir {out.parent}`"]
    (out/'report.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration-dir', type=Path, required=True)
    parser.add_argument('--trajectory-dir', type=Path, required=True)
    args = parser.parse_args()
    calibration = args.calibration_dir.resolve()
    trajectory = args.trajectory_dir.resolve()
    out = trajectory/'error_analysis'
    out.mkdir(exist_ok=True)
    report = json.loads((calibration/'result.json').read_text())
    exported = json.loads((trajectory/'summary.json').read_text())
    for path, digest in exported['source_sha256'].items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != digest:
            raise ValueError(f'Trajectory model/archive source changed: {path}')
    datasets, analyses, kinematics = [], [], []
    with np.load(calibration/'native_reconstructions.npz', allow_pickle=False) as archive:
        for item in exported['sessions']:
            session = Path(next(s for s in report['sessions'] if Path(s).name == item['session']))
            for rel in ('nokov/nokov_rigid_bodies.csv', 'nokov/nokov_rigid_body_markers.csv', 'pico/pico_tracker_poses.csv'):
                path = session/rel
                if hashlib.sha256(path.read_bytes()).hexdigest() != report['source_sha256'].get(str(path)):
                    raise ValueError(f'Raw source changed: {path}')
            d = process(session, report, archive, exported['trim_s'])
            np.testing.assert_equal(d['record']['heldout_motion_frames'], item['heldout_motion_frames'])
            for metric in ['position_mm', 'rotation_deg']:
                np.testing.assert_allclose(d['record']['heldout_clean_motion'][metric]['rms'], item['heldout_clean_motion'][metric]['rms'])
            a = describe(d)
            a['timing'], kin = timing_sensitivity(d, report, archive)
            datasets.append(d); analyses.append(a); kinematics.append(kin)
            print(a['session'][-3:], json.dumps(a, ensure_ascii=False), flush=True)
    ep = np.concatenate([d['ep'][d['heldout']] for d in datasets])
    er = np.concatenate([d['er'][d['heldout']] for d in datasets])
    pooled = {'frames': len(ep), 'position_mm': metric_summary(ep), 'rotation_deg': metric_summary(er),
              'position_within_percent': {str(v): float(np.mean(ep <= v)*100) for v in [5, 10, 20]},
              'rotation_within_percent': {str(v): float(np.mean(er <= v)*100) for v in [1, 2, 3, 5]},
              'session_balanced_position_rms_mm': float(np.sqrt(np.mean([a['position_mm']['rms']**2 for a in analyses]))),
              'session_balanced_rotation_rms_deg': float(np.sqrt(np.mean([a['rotation_deg']['rms']**2 for a in analyses])))}
    result = {'schema': 'pico_clean_trajectory_error_analysis_v1', 'parameters_refitted': False,
              'calibration_dir': str(calibration),
              'trajectory_and_raw_source_hashes_verified': True,
              'timing_sensitivity_is_diagnostic_only': True, 'pooled': pooled, 'sessions': analyses,
              'original_leave_one_recording_out_sparse': [{k: v for k, v in r.items() if k in ('heldout_session', 'heldout_odd_blocks', 'difference_from_shared_mm', 'difference_from_shared_deg')} for r in report['leave_one_recording_out']]}
    (out/'analysis.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    events = [e for a in analyses for e in a['threshold_events']]
    if events:
        with (out/'high_error_events.csv').open('w', encoding='utf-8-sig', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(events[0]))
            writer.writeheader(); writer.writerows(events)
    plots(datasets, analyses, kinematics, out/'diagnostics.png')
    write_report(result, out)
    print('POOLED', json.dumps(pooled), flush=True)


if __name__ == '__main__':
    main()
