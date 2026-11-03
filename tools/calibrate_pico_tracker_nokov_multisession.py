#!/usr/bin/env python3
"""Joint mount calibration across recordings with independently fixed time mappings.

All sessions share T_BH_H and the two T_Bs_Ts. World origins never enter the
head-relative closure equation. Only moving Tracker streams constrain the fit;
stationary streams remain in the diagnostic evaluation. Validation is performed
before the final all-data fit, both by time block and by recording.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from calibrate_pico_tracker_nokov import matrix_to_parameters, parameters_to_matrix
from pico_tracker_validation_core import (
    average_transforms, build_aligned_pair, inverse_transform, metric_summary,
    pose_errors, relative_transforms, se3_record, write_json,
)

SERIALS = {'left': 'PC2310MLL6151677G', 'right': 'PC2310MLL6151686G'}


def load_dataset(session, side):
    sync_path = session / 'synchronization/pico_nokov_sync.json'
    sync = json.loads(sync_path.read_text())
    nokov_path = session / 'nokov_cleaned/nokov_rigid_bodies_cleaned.csv'
    data = build_aligned_pair(session, sync, SERIALS[side], 'pico_hmd',
                              'pico_tracker_' + side, nokov_pose_csv=nokov_path)
    time = data.pico_relative_s - data.pico_relative_s[0]
    poses = data.nokov_tracker_rigid
    angle = np.degrees(Rotation.from_matrix(
        poses[0, :3, :3].T[None] @ poses[:, :3, :3]).magnitude())
    span = np.ptp(poses[:, :3, 3], axis=0) * 1000
    # Excitation is measured from NOKOV, without interpreting PICO confidence enums.
    active = np.percentile(angle, 95) >= 15 and np.linalg.norm(span) >= 30
    excitation = np.zeros(len(time), dtype=bool)
    local_blocks = np.floor(time / 2).astype(int)
    for number in np.unique(local_blocks):
        selected = local_blocks == number
        local = poses[selected]
        local_angle = np.degrees(Rotation.from_matrix(
            local[0, :3, :3].T[None] @ local[:, :3, :3]).magnitude())
        local_span = np.linalg.norm(np.ptp(local[:, :3, 3], axis=0)) * 1000
        if np.percentile(local_angle, 95) >= 10 and local_span >= 20:
            excitation[selected] = True
    usable = np.ones(len(time), dtype=bool)
    bad_events = []
    for name, source in [('pico_head', data.pico_head),
                         ('pico_tracker', data.pico_tracker),
                         ('nokov_head', data.nokov_head_rigid),
                         ('nokov_tracker', data.nokov_tracker_rigid)]:
        step = np.linalg.norm(np.diff(source[:, :3, 3], axis=0), axis=1)
        rotation_step = np.degrees(Rotation.from_matrix(
            np.swapaxes(source[:-1, :3, :3], 1, 2) @ source[1:, :3, :3]).magnitude())
        bad = (np.diff(time) <= .05) & ((step > .03) | (rotation_step > 10))
        for index in np.flatnonzero(bad):
            usable &= ~((time >= time[index] - .15) & (time <= time[index+1] + .15))
        bad_events.append({'source': name, 'jump_count': int(bad.sum())})
    block = np.floor(time / 8).astype(int)
    # Guard both ends of each 8-second block; split never depends on residuals.
    interior = (time % 8 >= .5) & (time % 8 < 7.5)
    return dict(session=session.name, side=side, sync_status=sync['status'],
                sync_quality=sync['quality'], data=data, time=time,
                c=relative_transforms(data.nokov_head_rigid, data.nokov_tracker_rigid),
                q=relative_transforms(data.pico_head, data.pico_tracker),
                active=bool(active), span_mm=span.tolist(),
                rotation_p95_deg=float(np.percentile(angle, 95)), usable=usable,
                fit_usable=usable & excitation,
                train=usable & excitation & interior & (block % 2 == 0),
                validation=usable & excitation & interior & (block % 2 == 1),
                bad_events=bad_events,
                source={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in [
                    sync_path, nokov_path, session/'pico/pico_head_poses.csv',
                    session/'pico/pico_tracker_poses.csv']})


def fit(datasets, initial, selection='fit_usable', excluded_session=None, half=None):
    groups = []
    for item in datasets:
        if not item['active'] or item['session'] == excluded_session:
            continue
        mask = item[selection].copy()
        if half and item['side'] == 'left':
            midpoint = .5 * item['time'][-1]
            mask &= (item['time'] <= midpoint) if half == 'first' else (item['time'] > midpoint)
        indices = np.flatnonzero(mask)
        # At most 10 Hz, preserving common physical weighting across recordings.
        if len(indices):
            keep = np.r_[True, np.diff(np.floor(item['time'][indices] * 10)) > 0]
            indices = indices[keep]
        if len(indices) >= 30:
            groups.append((item, indices))
    sides = sorted({item['side'] for item, _ in groups})
    if not sides:
        raise RuntimeError('No informative fitting groups')
    names = ['head'] + sides
    x0 = np.concatenate([matrix_to_parameters(initial[name]) for name in names])

    def unpack(values):
        return {name: parameters_to_matrix(values[6*i:6*i+6]) for i, name in enumerate(names)}

    def residual(values):
        transforms = unpack(values)
        rows = []
        for item, indices in groups:
            lhs = item['c'][indices] @ transforms[item['side']]
            rhs = transforms['head'] @ item['q'][indices]
            delta = inverse_transform(lhs) @ rhs
            rows.extend([delta[:, :3, 3].reshape(-1) / .01,
                         Rotation.from_matrix(delta[:, :3, :3]).as_rotvec().reshape(-1) / np.deg2rad(1)])
        return np.concatenate(rows)

    solution = least_squares(residual, x0, loss='soft_l1', f_scale=1,
                             max_nfev=300, xtol=1e-9, ftol=1e-9, gtol=1e-8)
    return unpack(solution.x), dict(success=bool(solution.success), cost=float(solution.cost),
        nfev=solution.nfev, optimality=float(solution.optimality),
        groups=[dict(session=item['session'], side=item['side'], rows=len(indices))
                for item, indices in groups], available_sides=sides)


def errors(item, transforms):
    return pose_errors(item['c'] @ transforms[item['side']], transforms['head'] @ item['q'])


def metrics(item, transforms, selection=None):
    if item['side'] not in transforms:
        return {'status': 'unavailable_no_active_training_stream_for_side'}
    position, rotation = errors(item, transforms)
    mask = np.ones(len(position), dtype=bool) if selection is None else item[selection]
    if not mask.any():
        return {'status': 'no_samples'}
    return dict(position_mm=metric_summary(position[mask], 1000),
                rotation_deg=metric_summary(rotation[mask], 180/np.pi))


def transform_difference(first, second):
    position, rotation = pose_errors(first[None], second[None])
    return dict(position_mm=float(position[0]*1000), rotation_deg=float(np.degrees(rotation[0])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir', type=Path, action='append', required=True)
    parser.add_argument('--initial-calibration', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--allow-needs-review-sync', action='store_true')
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    sessions = sorted({p.resolve() for p in args.session_dir})
    if len(sessions) < 2:
        parser.error('At least two sessions are required')
    datasets = [load_dataset(session, side) for session in sessions for side in SERIALS]
    if any(x['sync_status'] != 'ok' for x in datasets) and not args.allow_needs_review_sync:
        parser.error('Synchronization needs review; diagnostic override required')
    baseline = json.loads(args.initial_calibration.read_text())
    initial = {'head': np.array(baseline['T_BH_H']['matrix'])}
    initial.update({side: np.array(baseline['pairs'][side]['T_Bs_Ts']['matrix']) for side in SERIALS})
    # Initialize the newly moving left Tracker using the shared head mount.
    active_left = [x for x in datasets if x['active'] and x['side'] == 'left']
    if active_left:
        initial['left'] = average_transforms(np.concatenate([
            inverse_transform(x['c'][x['usable']]) @ initial['head'] @ x['q'][x['usable']]
            for x in active_left]))
    print('Informative groups:', [(x['session'], x['side']) for x in datasets if x['active']], flush=True)
    block_model, block_info = fit(datasets, initial, selection='train')
    final, final_info = fit(datasets, block_model)
    # Different starting points must converge to the same physical mount solution.
    alternative = {name: value.copy() for name, value in initial.items()}
    for side in SERIALS:
        alternative[side] = np.eye(4)
    alternate, alternate_info = fit(datasets, alternative)
    multistart = {name: transform_difference(final[name], alternate[name]) for name in final}
    rows = []
    for item in datasets:
        rows.append(dict(session=item['session'], side=item['side'], active_for_fit=item['active'],
            aligned_rows=len(item['time']), usable_rows=int(item['usable'].sum()),
            excited_usable_rows=int(item['fit_usable'].sum()),
            world_motion_span_xyz_mm=item['span_mm'], world_rotation_from_first_p95_deg=item['rotation_p95_deg'],
            sync_status=item['sync_status'], sync_quality=item['sync_quality'],
            jump_events=item['bad_events'],
            baseline_all=metrics(item, {'head':np.array(baseline['T_BH_H']['matrix']),
                **{side:np.array(baseline['pairs'][side]['T_Bs_Ts']['matrix']) for side in SERIALS}}),
            final_all=metrics(item, final), final_usable=metrics(item, final, 'usable'),
            final_fit_support=metrics(item, final, 'fit_usable'),
            heldout_blocks=metrics(item, block_model, 'validation')))
    folds = []
    for session in sessions:
        fitted, info = fit(datasets, initial, excluded_session=session.name)
        fold = dict(heldout_session=session.name, fit=info,
                    transforms={name:se3_record(value) for name,value in fitted.items()},
                    evaluations=[dict(side=x['side'], active=x['active'], all_rows=metrics(x, fitted),
                                      usable_rows=metrics(x, fitted, 'usable'),
                                      active_support=metrics(x, fitted, 'fit_usable'))
                                 for x in datasets if x['session'] == session.name])
        folds.append(fold)
        print('Completed leave-one-session-out:', session.name, flush=True)
    first, first_info = fit(datasets, initial, half='first')
    second, second_info = fit(datasets, initial, half='second')
    stability = {name:transform_difference(first[name],second[name]) for name in first if name in second}
    warnings = []
    if any(x['sync_status'] != 'ok' for x in datasets):
        warnings.append('One or more fixed time mappings have needs_review status.')
    for side in SERIALS:
        active_sessions = sorted({x['session'] for x in datasets if x['side']==side and x['active']})
        if len(active_sessions)<2:
            warnings.append(f'{side}: only {len(active_sessions)} recording with active Tracker motion; independent moving-session validation unavailable.')
    if not all(x['heldout_blocks'].get('rotation_deg',{}).get('p95',float('inf'))<=5 and
               x['heldout_blocks'].get('position_mm',{}).get('p95',float('inf'))<=30
               for x in rows if x['active_for_fit']):
        warnings.append('At least one active stream exceeds held-out block P95 limits (30 mm / 5 deg).')
    if not final_info['success']:
        warnings.append('Final nonlinear fit did not converge.')
    for fold in folds:
        for evaluation in fold['evaluations']:
            error=evaluation['active_support']
            if evaluation['active'] and 'position_mm' in error and (
                    error['position_mm']['p95']>30 or error['rotation_deg']['p95']>5):
                warnings.append(f"Independent held-out {fold['heldout_session']} {evaluation['side']} exceeds 30 mm / 5 deg P95.")
    if stability.get('left',{}).get('rotation_deg',0)>5:
        warnings.append('Left mount estimates from the two halves of its moving recording differ by more than 5 deg.')
    result = dict(schema='pico_nokov_multisession_mount_extrinsics_v1',
        status='needs_review' if warnings else 'ok', warnings=warnings,
        transform_convention='T_A_B maps B coordinates into A; PICO device basis is FLU; translations are metres.',
        equation='T_BH_Bs @ T_Bs_Ts = T_BH_H @ T_H_Ts',
        mounting_unchanged_confirmed_by_user=True, sessions=[str(p) for p in sessions],
        T_BH_H=se3_record(final['head']),
        pairs={side:dict(pico_tracker_serial=SERIALS[side],nokov_tracker_rigid_body='pico_tracker_'+side,
                        T_Bs_Ts=se3_record(final[side]), T_Ts_Bs=se3_record(inverse_transform(final[side])))
               for side in SERIALS},
        fit=final_info, block_validation_fit=block_info,
        block_validation_transforms={name:se3_record(value) for name,value in block_model.items()},
        protocol=dict(position_scale_m=.01,rotation_scale_deg=1,loss='soft_l1',
            maximum_sample_hz=10, sample_weight='equal per retained time sample; no frame-count overweighting',
            active_motion_thresholds=dict(world_rotation_from_first_p95_min_deg=15,position_range_norm_min_mm=30),
            local_excitation='Only 2-second NOKOV world-motion windows with rotation P95 >=10 deg and position range norm >=20 mm enter fitting; independent of fitted residuals.',
            calibration_jump_rejection='30 mm or 10 degree steps in <=50 ms, with 150 ms padding; all-row metrics also reported',
            block_split='8 s blocks, even for fit / odd for validation, 0.5 s boundary guard',
            time_mapping='Each recording synchronized separately; fixed before fitting mounts; no residual-driven clock adjustment',
            final_fit='All usable rows of active streams; final-fit residuals are not held-out validation'),
        datasets=rows, leave_one_session_out=folds,
        left_temporal_stability=dict(differences=stability, first_fit=first_info,second_fit=second_info,
            first_transforms={name:se3_record(value) for name,value in first.items()},
            second_transforms={name:se3_record(value) for name,value in second.items()}),
        multistart_difference=multistart, alternate_fit=alternate_info,
        source_sha256={key:value for item in datasets for key,value in item['source'].items()},
        initial_calibration=str(args.initial_calibration.resolve()))
    write_json(output/'result.json',result)
    fields=['session','side','time_s','active_for_fit','usable_for_fit','excited_usable',
            'position_error_mm','rotation_error_deg','baseline_position_error_mm','baseline_rotation_error_deg']
    with (output/'frame_metrics.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        original={'head':np.array(baseline['T_BH_H']['matrix']),
                  **{side:np.array(baseline['pairs'][side]['T_Bs_Ts']['matrix']) for side in SERIALS}}
        for item in datasets:
            p,q=errors(item,final);bp,bq=errors(item,original)
            for i,t in enumerate(item['time']):
                writer.writerow(dict(session=item['session'],side=item['side'],time_s=float(t),
                    active_for_fit=int(item['active']),usable_for_fit=int(item['usable'][i]),
                    excited_usable=int(item['fit_usable'][i]),
                    position_error_mm=float(p[i]*1000),rotation_error_deg=float(np.degrees(q[i])),
                    baseline_position_error_mm=float(bp[i]*1000),baseline_rotation_error_deg=float(np.degrees(bq[i]))))
    print('Status:', result['status'], 'Result:', output/'result.json', flush=True)
    for side in SERIALS:
        print(side,json.dumps(result['pairs'][side]['T_Bs_Ts']),flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
