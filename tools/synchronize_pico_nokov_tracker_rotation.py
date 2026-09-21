#!/usr/bin/env python3
"""Masked Tracker-only rotation synchronization with disjoint block validation.

The exported mapping is fitted on even blocks only. Odd blocks never tune it.
Clock rate stays at the host prior; there is no motion-based drift fitting.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import load_pico_pose_csv, load_nokov_pose_csv, write_json
from synchronize_pico_nokov import host_clock_prior


def masked_signal(poses, origin, scale, hz=100., smooth_ms=200., padding=.15):
    t = (poses.timestamps - origin).astype(float) * scale
    dt = np.diff(t)
    r = Rotation.from_quat(poses.quaternions_xyzw)
    angle = (r[:-1].inv() * r[1:]).magnitude()
    speed = angle / np.maximum(dt, 1e-12)
    bad = (dt <= 0) | (dt > .05) | (angle > np.deg2rad(10)) | (speed > 15)
    intervals = []
    for i in np.flatnonzero(bad):
        lo, hi = float(t[i] - padding), float(t[i+1] + padding)
        if intervals and lo <= intervals[-1][1]:
            intervals[-1][1] = max(intervals[-1][1], hi)
        else:
            intervals.append([lo, hi])
    speed[bad] = np.nan
    grid = np.arange(t[0], t[-1], 1 / hz)
    values = np.interp(grid, (t[:-1]+t[1:])/2, speed, left=np.nan, right=np.nan)
    for lo, hi in intervals:
        values[(grid >= lo) & (grid <= hi)] = np.nan
    # Every sample in the centered smoothing kernel must be valid. No gap filling.
    width = max(1, int(round(smooth_ms * hz / 1000)))
    width += (width % 2 == 0)
    kernel = np.ones(width)
    good = np.isfinite(values)
    count = np.convolve(good.astype(float), kernel, 'same')
    filtered = np.convolve(np.nan_to_num(values), kernel / width, 'same')
    filtered[count < width - 1e-6] = np.nan
    return grid, filtered, {'raw_rows': len(t), 'bad_steps': int(bad.sum()),
                            'excluded_intervals_s': intervals,
                            'valid_grid_rows': int(np.isfinite(filtered).sum())}


def correlation(x, y):
    if len(x) < 3 or np.std(x) < 1e-10 or np.std(y) < 1e-10:
        return float('nan')
    return float(np.corrcoef(x, y)[0, 1])


def peak(offsets, scores):
    if not np.isfinite(scores).any():
        raise RuntimeError('No informative motion blocks for fitting')
    i = int(np.nanargmax(scores))
    value = float(offsets[i])
    if 0 < i < len(scores)-1:
        curvature = scores[i-1] - 2*scores[i] + scores[i+1]
        if np.isfinite(curvature) and curvature < -1e-12:
            delta = .5*(scores[i-1]-scores[i+1])/curvature
            if abs(delta) <= 1:
                value += float(delta*(offsets[1]-offsets[0]))
    return value, i in (0, len(scores)-1)


def score_blocks(blocks, offsets):
    # Equal weight per side, then equal weight per informative block of that side.
    sides = sorted(set(b['side'] for b in blocks))
    if not sides:
        return np.full(len(offsets), np.nan)
    return np.mean([np.mean([b['scores'] for b in blocks if b['side']==s], axis=0)
                    for s in sides], axis=0)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--session-dir', type=Path, required=True)
    ap.add_argument('--pair', action='append', required=True, help='NAME,SERIAL,NOKOV_RIGID')
    ap.add_argument('--nokov-rigid-body-csv', type=Path,
                    help='use this cleaned/filtered rigid-body CSV instead of the raw session CSV')
    ap.add_argument('--nokov-time-scale', type=float, default=.001,
                    help='seconds per device_timestamp_raw unit; default: 0.001')
    ap.add_argument('--output-dir', type=Path)
    ap.add_argument('--old-sync-json', type=Path,
                    help='optional legacy mapping used only for side-by-side diagnostics')
    ap.add_argument('--smooth-ms', type=float, default=200.)
    ap.add_argument('--block-s', type=float, default=8.)
    args = ap.parse_args()
    if (args.smooth_ms < 0 or args.smooth_ms > 500 or args.block_s < 4
            or args.nokov_time_scale <= 0):
        ap.error('smooth-ms must be in [0,500], block-s >= 4 and nokov-time-scale > 0')
    pairs = [v.split(',') for v in args.pair]
    if any(len(p)!=3 or not all(p) for p in pairs) or len({p[0] for p in pairs}) != len(pairs):
        ap.error('Pairs require unique names and NAME,SERIAL,NOKOV_RIGID')
    s = args.session_dir.resolve()
    out = (args.output_dir or s/'synchronization').resolve()
    out.mkdir(parents=True, exist_ok=True)
    nokov_csv = (args.nokov_rigid_body_csv or s/'nokov/nokov_rigid_bodies.csv').resolve()
    loaded = [(name, serial, rigid,
               load_pico_pose_csv(s/'pico/pico_tracker_poses.csv', serial),
               load_nokov_pose_csv(nokov_csv, rigid))
              for name, serial, rigid in pairs]
    po, no = int(loaded[0][3].timestamps[0]), int(loaded[0][4].timestamps[0])
    priors = []
    for name, serial, rigid, p, n in loaded:
        a, b, report = host_clock_prior(s/'pico/pico_tracker_poses.csv',
                                      nokov_csv, serial, rigid, args.nokov_time_scale)
        b += (a*(po-int(p.timestamps[0]))*1e-9
              + (int(n.timestamps[0])-no)*args.nokov_time_scale)
        priors.append({'side': name, 'a': a, 'b_s_common_origins': b, 'details': report})
    a = float(np.median([p['a'] for p in priors]))
    prior_b = float(np.median([p['b_s_common_origins'] for p in priors]))
    offsets = prior_b + np.arange(-100, 101)*.001
    old_path = args.old_sync_json.resolve() if args.old_sync_json else None
    old = json.loads(old_path.read_text())['time_mapping'] if old_path else None
    if old:
        old_a = old.get('a', 1.)
        old_b = (old['b_s'] + old_a*(po-int(old['pico_origin_timestamp_ns']))*1e-9
                 + (int(old['nokov_origin_timestamp_raw'])-no)*args.nokov_time_scale)
    all_blocks, excluded_blocks, signals, masks = [], [], {}, {}
    for name, serial, rigid, p, n in loaded:
        pt, pv, pm = masked_signal(p, po, 1e-9, smooth_ms=args.smooth_ms)
        nt, nv, nm = masked_signal(
            n, no, args.nokov_time_scale, smooth_ms=args.smooth_ms
        )
        candidates = np.array([np.interp(a*pt+b, nt, nv, left=np.nan, right=np.nan) for b in offsets])
        old_y = (np.interp(old_a*pt+old_b, nt, nv, left=np.nan, right=np.nan) if old else np.full(len(pt), np.nan))
        # All candidates and the old mapping use exactly the same valid samples.
        common = np.isfinite(pv) & np.all(np.isfinite(candidates), axis=0)
        if old:
            common &= np.isfinite(old_y)
        masks[name] = {'pico': pm, 'nokov': nm}
        signals[name] = (pt, pv, nt, nv, common, old_y)
        for index, start in enumerate(np.arange(0, pt[-1], args.block_s)):
            # Guard bigger than filter support + offset search, for independent folds.
            keep = common & (pt >= start+.5) & (pt < start+args.block_s-.5)
            x = pv[keep]
            y0 = candidates[len(offsets)//2, keep]
            info = {'side': name, 'index': index, 'start_s': float(start),
                    'end_s': float(min(start+args.block_s, pt[-1])),
                    'fold': 'train' if index%2==0 else 'validation', 'rows': int(keep.sum())}
            if len(x)<150 or np.std(x)<.15 or np.std(y0)<.15:
                excluded_blocks.append({**info, 'reason': 'less than 1.5s common support or speed std <0.15 rad/s'})
                continue
            scores = np.array([correlation(x, y[keep]) for y in candidates])
            best, boundary = peak(offsets, scores)
            all_blocks.append({**info, 'scores': scores, 'keep': keep,
                               'best_b_s': best, 'boundary_peak': boundary})
    train = [b for b in all_blocks if b['fold']=='train']
    validation = [b for b in all_blocks if b['fold']=='validation']
    scores = score_blocks(train, offsets)
    best_b, boundary = peak(offsets, scores)
    independent = {}
    for name, *_ in loaded:
        selected = [b for b in train if b['side']==name]
        if selected:
            side_b, edge = peak(offsets, score_blocks(selected, offsets))
            independent[name] = {'b_s': side_b, 'boundary_peak': edge, 'training_blocks': len(selected)}
    blocks = []
    for block in all_blocks:
        pt, pv, nt, nv, common, old_y = signals[block['side']]
        keep = block['keep']
        new_y = np.interp(a*pt+best_b, nt, nv, left=np.nan, right=np.nan)
        x = pv[keep]
        record = {k:v for k,v in block.items() if k not in ('scores','keep')}
        record.update(new_correlation=correlation(x,new_y[keep]),
                      new_speed_rmse_rad_s=float(np.sqrt(np.mean((x-new_y[keep])**2))),
                      residual_to_exported_ms=(block['best_b_s']-best_b)*1000)
        if old:
            record.update(old_correlation=correlation(x, old_y[keep]),
                          old_speed_rmse_rad_s=float(np.sqrt(np.mean((x-old_y[keep])**2))))
        blocks.append(record)
    summaries = {}
    for fold in ['train', 'validation']:
        selected = [b for b in blocks if b['fold']==fold]
        keys = ['new_correlation','new_speed_rmse_rad_s'] + (['old_correlation','old_speed_rmse_rad_s'] if old else [])
        summaries[fold] = {'blocks': len(selected), **{k:float(np.mean([b[k] for b in selected])) if selected else None for k in keys}}
    side_spread = (max(v['b_s'] for v in independent.values())-min(v['b_s'] for v in independent.values()))*1000 if len(independent)>1 else None
    vr = [abs(b['residual_to_exported_ms']) for b in blocks if b['fold']=='validation' and not b['boundary_peak']]
    residual_p95 = float(np.percentile(vr,95)) if vr else None
    reasons = []
    if boundary: reasons.append('training optimum at search boundary')
    for name, *_ in loaded:
        for fold in ['train','validation']:
            selected = [b for b in blocks if b['side']==name and b['fold']==fold]
            if len(selected)<2: reasons.append(f'{name}: fewer than two informative {fold} blocks')
            elif np.mean([b['new_correlation'] for b in selected])<.90: reasons.append(f'{name}: {fold} correlation below 0.90')
    if side_spread is None or side_spread>10: reasons.append('independent side training offsets unavailable or differ by >10ms')
    if residual_p95 is None or residual_p95>10: reasons.append('held-out block offset residual P95 unavailable or >10ms')
    if any(b['boundary_peak'] for b in blocks): reasons.append('one or more block optima at search boundary')
    mapping = {'equation':'nokov_relative_s = a * pico_relative_s + b_s', 'a':a, 'b_s':best_b,
               'pico_origin_timestamp_ns':po, 'nokov_origin_timestamp_raw':no,
               'nokov_origin_field':'device_timestamp_raw',
               'nokov_seconds_per_timestamp_unit':args.nokov_time_scale}
    report = {'schema':'pico_nokov_time_synchronization_v1', 'status':'ok' if not reasons else 'needs_review',
              'time_mapping':mapping, 'signal':{'type':'Tracker world-frame angular-speed magnitude',
              'synchronization_strategy':'host_prior_masked_rotation_even_blocks_fit_odd_blocks_validate',
              'smooth_ms':args.smooth_ms, 'resample_hz':100, 'pairs':pairs},
              'host_time_prior':{'a':a,'b_s':prior_b,'sides':priors},
              'protocol':{'block_s':args.block_s,'block_edge_guard_s':.5,'training':'even numbered blocks',
                          'validation':'odd numbered blocks; excluded from exported fit',
                          'jump_deg':10,'max_speed_rad_s':15,'max_gap_s':.05,'mask_padding_s':.15,
                          'minimum_speed_std_rad_s':.15,'search_window_ms':100,'search_step_ms':1,
                          'common_support':(
                              'intersection across all candidate offsets and optional legacy mapping'
                              if old else 'intersection across all candidate offsets'
                          ),
                          'limits':'empirical consistency, not absolute hardware timing accuracy; no motion clock-rate fit'},
              'quality':{'folds':summaries,'independent_side_fits':independent,'side_offset_spread_ms':side_spread,
                         'validation_offset_residual_p95_ms':residual_p95,'review_reasons':reasons},
              'blocks':blocks,'excluded_blocks':excluded_blocks,'masks':masks,
              'nokov_rigid_body_csv':str(nokov_csv),
              'old_sync_json':str(old_path) if old else None}
    write_json(out/'pico_nokov_sync.json', report)
    with (out/'offset_candidates.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['offset_s','training_mean_correlation']);w.writerows(zip(offsets,scores))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(len(signals)+1,1,figsize=(14,3*(len(signals)+1)),squeeze=False)
    for ax,(name,(pt,pv,nt,nv,common,old_y)) in zip(axes[:,0], signals.items()):
        new_y=np.interp(a*pt+best_b,nt,nv,left=np.nan,right=np.nan)
        ax.plot(pt,pv,label='PICO');ax.plot(pt,new_y,label='NOKOV new',alpha=.8)
        ax.set_title(name+' Tracker-only rotation; gaps remain masked');ax.set_ylabel('rad/s');ax.legend()
        with (out/f'{name}_aligned_signals.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['pico_relative_s','pico_speed','nokov_new_speed','nokov_old_speed','common_support'])
            w.writerows(zip(pt,pv,new_y,old_y,common.astype(int)))
    ax=axes[-1,0]
    for name in signals:
        for fold,marker in [('train','o'),('validation','x')]:
            selected=[b for b in blocks if b['side']==name and b['fold']==fold]
            ax.scatter([(b['start_s']+b['end_s'])/2 for b in selected],
                       [b['residual_to_exported_ms'] for b in selected],label=name+' '+fold,marker=marker)
    ax.axhline(0,color='k');ax.set_ylabel('block offset - exported (ms)');ax.set_xlabel('PICO relative seconds');ax.legend()
    fig.tight_layout();fig.savefig(out/'pico_nokov_sync.png',dpi=140);plt.close(fig)
    print(json.dumps({'output':str(out),'status':report['status'],'mapping':mapping,'quality':report['quality']},indent=2))
    return 0 if not reasons else 1


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        print(f'[FAIL] Tracker rotation synchronization: {exc}', file=sys.stderr)
        raise SystemExit(2)
