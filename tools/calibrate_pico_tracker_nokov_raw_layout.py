#!/usr/bin/env python3
"""Fresh raw Tracker/NOKOV calibration; no saved mount or historical marker data.

Each recording has an independent clock/world registration. A shared body-to-
Tracker mount is solved from relative motions, then checked on held-out blocks
and independent recordings. This module does not read old calibration results.
"""
from __future__ import annotations
import argparse
from collections import Counter
import hashlib
import itertools
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares,linear_sum_assignment
from scipy.spatial.transform import Rotation,Slerp
from pico_tracker_validation_core import average_transforms,inverse_transform,pose_errors,se3_record,metric_summary,write_json
from synchronize_pico_nokov import host_clock_prior
from tcp_calibration_io import DEFAULT_QUALITY,grow_bad,load_pico,marker_clouds,pose_stream,read_csv

SERIAL,BODY='PC2310MLL6151686G','pico_tracker_right_7'
MARKER_COUNT=7

def pack(t):
    return np.r_[Rotation.from_matrix(t[:3, :3]).as_rotvec(), t[:3, 3]]

def unpack(v):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = Rotation.from_rotvec(v[:3]).as_matrix(), v[3:6]
    return t

def prepare_template(session):
    raw = [r for r in read_csv(session/'nokov/nokov_rigid_bodies.csv') if r['rigid_body_name'] == BODY]
    n = pose_stream(raw, False, DEFAULT_QUALITY)
    clouds = marker_clouds(session/'nokov/nokov_rigid_body_markers.csv', BODY)
    values = []
    good = n.good
    for i, row in enumerate(raw):
        if n.host_ns[i]-n.host_ns[0] > 8e9:
            break
        cloud = clouds.get(int(row['frame_no']), [])
        cc = dict(cloud)
        if good[i] and len(cloud) == MARKER_COUNT and set(cc) == set(range(1, MARKER_COUNT+1)):
            world = np.array([cc[k] for k in range(1, MARKER_COUNT+1)])
            values.append((world-n.matrices[i, :3, 3]*1000)@n.matrices[i, :3, :3])
    if len(values) < 100:
        raise ValueError('insufficient native marker evidence for new template')
    template = np.median(values, axis=0)
    return template, {'source': str(session), 'native_time_window_s': [0, 8], 'samples': len(values),
                      'body_positions_mm': {str(k+1): v.tolist() for k, v in enumerate(template)},
                      'definition': 'fresh median SDK-inverted observed marker centres, local to this recording rigid-body definition'}

def align_templates(template, other):
    """Identify one physical layout even when the SDK changes its body frame."""
    permutations = np.array(list(itertools.permutations(range(MARKER_COUNT))))
    candidates = other[permutations]
    a = template-template.mean(axis=0)
    b = candidates-candidates.mean(axis=1, keepdims=True)
    u, _, vt = np.linalg.svd(np.einsum('ki,nkj->nij', a, b))
    rotations = np.swapaxes(vt, 1, 2)@np.swapaxes(u, 1, 2)
    flipped = np.linalg.det(rotations) < 0
    vt[flipped, -1] *= -1
    rotations = np.swapaxes(vt, 1, 2)@np.swapaxes(u, 1, 2)
    shape = np.sqrt(np.mean(np.sum((np.einsum('kj,nij->nki', a, rotations)-b)**2, axis=2), axis=1))
    order = np.argsort(shape)
    best = int(order[0])
    offset = np.eye(4)
    offset[:3, :3] = rotations[best]
    offset[:3, 3] = (candidates[best].mean(axis=0)-rotations[best]@template.mean(axis=0))*.001
    return offset, dict(permutation_to_reference=(permutations[best]+1).tolist(),
        shape_rms_mm=float(shape[best]), second_best_shape_rms_mm=float(shape[order[1]]),
        body_local_rms_difference_mm=float(np.sqrt(np.mean(np.sum((candidates[best]-template)**2,axis=1)))),
        T_native_sdk_body_reference_body=se3_record(offset),
        coordinate_rotation_deg=float(np.degrees(Rotation.from_matrix(offset[:3,:3]).magnitude())))


def prepare_session(session, template, sdk_body_from_reference=None):
    raw = [r for r in read_csv(session/'nokov/nokov_rigid_bodies.csv') if r['rigid_body_name'] == BODY]
    n = pose_stream(raw, False, DEFAULT_QUALITY)
    p = load_pico(session/'pico/pico_tracker_poses.csv', SERIAL, DEFAULT_QUALITY, 'right')
    clouds = marker_clouds(session/'nokov/nokov_rigid_body_markers.csv', BODY)

    centre = template-template.mean(axis=0)
    tri = np.triu_indices(MARKER_COUNT, 1)
    reference_distances = np.linalg.norm(template[:, None]-template[None, :], axis=2)[tri]
    audits = []
    for i, row in enumerate(raw):
        cloud = clouds.get(int(row['frame_no']), [])
        cc = dict(cloud)
        diag = {'frame_no': row['frame_no'], 'host_perf_ns': int(n.host_ns[i]),
                'device_timestamp_raw': row['device_timestamp_raw']}
        if len(cloud) != MARKER_COUNT or set(cc) != set(range(1, MARKER_COUNT+1)):
            n.reasons[i].add('missing_or_duplicate_markers')
        else:
            world = np.array([cc[k] for k in range(1, MARKER_COUNT+1)])
            m = n.matrices[i] if sdk_body_from_reference is None else n.matrices[i]@sdk_body_from_reference
            local = (world-m[:3, 3]*1000)@m[:3, :3]
            cost=np.sum((template[:,None,:]-local[None,:,:])**2,axis=2)
            assignment_rows,assignment_columns=linear_sum_assignment(cost)
            chosen=np.empty(MARKER_COUNT,dtype=int);chosen[assignment_rows]=assignment_columns
            best_cost=float(cost[assignment_rows,assignment_columns].sum())
            second_cost=float('inf')
            # Exact second-best assignment: forbid each edge of the best matching.
            # This gives the same margin as exhaustive permutations without 7! arrays per frame.
            for a,b in zip(assignment_rows,assignment_columns):
                alternative=cost.copy();alternative[a,b]=np.inf
                ar,ac=linear_sum_assignment(alternative)
                second_cost=min(second_cost,float(alternative[ar,ac].sum()))
            assignment_margin=float(np.sqrt(second_cost/MARKER_COUNT)-np.sqrt(best_cost/MARKER_COUNT))
            observed = world[chosen]
            u, _, vt = np.linalg.svd(centre.T@(observed-observed.mean(axis=0)))
            rotation = vt.T@u.T
            if np.linalg.det(rotation) < 0:
                vt[-1] *= -1
                rotation = vt.T@u.T
            translation = observed.mean(axis=0)-rotation@template.mean(axis=0)
            shape = float(np.sqrt(np.mean(np.sum((template@rotation.T+translation-observed)**2, axis=1))))
            pair = float(np.sqrt(np.mean((reference_distances-np.linalg.norm(observed[:, None]-observed[None, :], axis=2)[tri])**2)))
            margin = assignment_margin
            diag.update(assignment=','.join(str(k+1) for k in chosen), shape_rms_mm=shape,
                        pair_rms_mm=pair, assignment_margin_mm=margin,
                        sdk_change_position_mm=float(np.linalg.norm(translation-m[:3, 3]*1000)),
                        sdk_change_rotation_deg=float(np.degrees(Rotation.from_matrix(rotation.T@m[:3, :3]).magnitude())))
            n.matrices[i, :3, :3], n.matrices[i, :3, 3] = rotation, translation*.001
            if shape > .75 or pair > .75 or margin < 1:
                n.reasons[i].add('geometry_or_assignment')
        audits.append(diag)
    for i in np.flatnonzero(grow_bad(n.host_ns, ~n.good, .1)):
        n.reasons[i].add('geometry_guard')
    # Check discontinuities after marker reconstruction, without filling them.
    dp = np.linalg.norm(np.diff(n.matrices[:, :3, 3], axis=0), axis=1)*1000
    dr = np.degrees(Rotation.from_matrix(np.swapaxes(n.matrices[:-1, :3, :3], 1, 2)@n.matrices[1:, :3, :3]).magnitude())
    reconstructed_jumps = np.r_[False, (dp > 100) | (dr > 30)]
    for i in np.flatnonzero(grow_bad(n.host_ns, reconstructed_jumps, .1)):
        n.reasons[i].add('reconstructed_jump_guard')
    for i, d in enumerate(audits):
        d.update(good=int(not n.reasons[i]), reasons=';'.join(sorted(n.reasons[i])))
    a, b, clock = host_clock_prior(session/'pico/pico_tracker_poses.csv', session/'nokov/nokov_rigid_bodies.csv', SERIAL, BODY, .001)
    nt = (n.device_ns-n.device_ns[0])*1e-9
    pt = a*(p.device_ns-p.device_ns[0])*1e-9+b
    sl = Slerp(nt, Rotation.from_matrix(n.matrices[:, :3, :3]))

    def interpolate(times):
        mats = np.repeat(np.eye(4)[None], len(times), axis=0)
        mats[:, :3, :3] = sl(times).as_matrix()
        mats[:, :3, 3] = np.column_stack([np.interp(times, nt, n.matrices[:, k, 3]) for k in range(3)])
        return mats

    # Common valid support for every timing correction in [-150,+150] ms.
    bad = grow_bad(n.device_ns, ~n.good, .15)
    bracket = np.clip(np.searchsorted(nt, pt), 1, len(nt)-1)
    usable = p.good & ~bad[bracket] & ~bad[bracket-1]
    usable &= (nt[bracket]-nt[bracket-1] <= .05) & (pt > nt[0]+.15) & (pt < nt[-1]-.15)
    host_relative = (p.host_ns-p.host_ns[0])*1e-9
    # Detect rotational excitation in native NOKOV 2-second windows.
    # This does not use PICO/NOKOV fit errors or the TCP estimate.
    excited = np.zeros(len(p.rows), dtype=bool)
    n_host = (n.host_ns-p.host_ns[0])*1e-9
    for block in np.unique(np.floor(host_relative/2).astype(int)):
        ni = np.flatnonzero(n.good & (n_host >= block*2) & (n_host < block*2+2))
        if len(ni) < 20:
            continue
        r = Rotation.from_matrix(n.matrices[ni, :3, :3])
        angle = np.degrees((r[0].inv()*r).magnitude())
        span = np.linalg.norm(np.ptp(n.matrices[ni, :3, 3], axis=0))*1000
        if np.percentile(angle, 95) >= 5 and span >= 10:
            excited |= np.floor(host_relative/2).astype(int) == block
    ids = []
    for i in np.flatnonzero(usable & excited):
        if not ids or host_relative[i]-host_relative[ids[-1]] >= .1:
            ids.append(i)
    ids = np.array(ids, dtype=int)
    # Eight-second time blocks with 0.5-second edge guards.
    interior = (host_relative[ids] % 8 >= .5) & (host_relative[ids] % 8 < 7.5)
    ids = ids[interior]
    train = ids[(host_relative[ids]//8).astype(int) % 2 == 0]
    validation = ids[(host_relative[ids]//8).astype(int) % 2 == 1]
    return {'name': session.name, 'session': session, 'n': n, 'p': p, 'nt': nt, 'pt': pt,
            'interpolate': interpolate, 'train': train, 'validation': validation, 'all': ids,
            'clock': clock, 'audit': audits, 'raw_states': dict(Counter(row['tracker_confidence'] for row in p.rows))}

def initialize(datasets, selection):
    vectors_n, vectors_p = [], []
    selected = {}
    for d in datasets:
        ids = d[selection]
        if len(ids) < 10:
            continue
        # Spread initialization support over the entire selected recording.
        ids = ids[np.unique(np.linspace(0, len(ids)-1, min(100, len(ids))).astype(int))]
        n, p = d['interpolate'](d['pt'][ids]), d['p'].matrices[ids]
        i, j = np.triu_indices(len(ids), 1)
        an, bp = inverse_transform(n[i])@n[j], inverse_transform(p[i])@p[j]
        av, bv = Rotation.from_matrix(an[:, :3, :3]).as_rotvec(), Rotation.from_matrix(bp[:, :3, :3]).as_rotvec()
        keep = (np.linalg.norm(av, axis=1) > .1) & (np.linalg.norm(bv, axis=1) > .1)
        keep &= (np.linalg.norm(av, axis=1) < 2.8) & (np.linalg.norm(bv, axis=1) < 2.8)
        weight = np.sqrt(max(1, np.sum(keep)))
        vectors_n.append(av[keep]/weight); vectors_p.append(bv[keep]/weight)
        selected[d['name']] = (n, p)
    av, bv = np.vstack(vectors_n), np.vstack(vectors_p)
    u, excitation, vt = np.linalg.svd(av.T@bv)
    rx = u@np.diag([1, 1, np.linalg.det(u@vt)])@vt
    names = sorted(selected)
    world_rotations = {name: Rotation.from_matrix(n[:, :3, :3]@rx@np.swapaxes(p[:, :3, :3], 1, 2)).mean().as_matrix()
                       for name, (n, p) in selected.items()}
    lhs, rhs = [], []
    for k, name in enumerate(names):
        n, p = selected[name]
        rows = np.zeros((len(n), 3, 3+3*len(names)))
        rows[:, :, :3] = n[:, :3, :3]; rows[:, :, 3+3*k:6+3*k] = -np.eye(3)
        lhs.append(rows.reshape(-1, rows.shape[-1])/np.sqrt(len(n)))
        rhs.append((np.einsum('ij,nj->ni', world_rotations[name], p[:, :3, 3])-n[:, :3, 3]).reshape(-1)/np.sqrt(len(n)))
    solution = np.linalg.lstsq(np.vstack(lhs), np.concatenate(rhs), rcond=None)[0]
    x = np.eye(4); x[:3, :3], x[:3, 3] = rx, solution[:3]
    worlds = {}
    for k, name in enumerate(names):
        worlds[name] = np.eye(4)
        worlds[name][:3, :3], worlds[name][:3, 3] = world_rotations[name], solution[3+3*k:6+3*k]
    return x, worlds, excitation

def fit_mount(datasets, selection='train', fixed_x=None):
    datasets = [d for d in datasets if len(d[selection]) >= 10]
    x0, worlds, excitation = initialize(datasets, selection)
    if fixed_x is not None:
        x0 = fixed_x
        for d in datasets:
            ids = d[selection]
            worlds[d['name']] = average_transforms(d['interpolate'](d['pt'][ids])@x0@inverse_transform(d['p'].matrices[ids]))
    x_size = 0 if fixed_x is not None else 6
    start = np.r_[[] if fixed_x is not None else pack(x0),
                  np.concatenate([np.r_[pack(worlds[d['name']]), 0.] for d in datasets])]
    def decode(v):
        x = fixed_x if fixed_x is not None else unpack(v[:6])
        ys, offsets = {}, {}
        for k, d in enumerate(datasets):
            j = x_size+7*k; ys[d['name']] = unpack(v[j:j+6]); offsets[d['name']] = float(v[j+6])
        return x, ys, offsets
    def residual(v):
        x, ys, offsets = decode(v)
        blocks = []
        for d in datasets:
            ids = d[selection]
            n = d['interpolate'](d['pt'][ids]+offsets[d['name']])
            delta = inverse_transform(n@x)@(ys[d['name']]@d['p'].matrices[ids])
            weight = np.sqrt(100/len(ids))
            blocks.extend([delta[:, :3, 3].reshape(-1)/.005*weight,
                           Rotation.from_matrix(delta[:, :3, :3]).as_rotvec().reshape(-1)/np.deg2rad(1)*weight])
        return np.concatenate(blocks)
    lower, upper = np.full(len(start), -np.inf), np.full(len(start), np.inf)
    for k in range(len(datasets)):
        lower[x_size+7*k+6], upper[x_size+7*k+6] = -.15, .15
    solution = least_squares(residual, start, loss='soft_l1', bounds=(lower, upper), max_nfev=300)
    x, ys, offsets = decode(solution.x)
    singular = np.linalg.svd(solution.jac, compute_uv=False)
    return {'x': x, 'worlds': ys, 'offsets': offsets,
            'diagnostics': {'success': bool(solution.success), 'message': solution.message, 'nfev': solution.nfev,
                            'jacobian_rank': int(np.linalg.matrix_rank(solution.jac)), 'parameters': len(start),
                            'jacobian_condition': float(singular[0]/singular[-1]),
                            'initial_rotation_excitation': excitation.tolist(),
                            'samples': {d['name']: len(d[selection]) for d in datasets}}}

def evaluate(d, model, selection):
    ids = d[selection]
    if not len(ids):
        return {'count': 0}
    name = d['name']
    n = d['interpolate'](d['pt'][ids]+model['offsets'][name])
    ep, er = pose_errors(n@model['x'], model['worlds'][name]@d['p'].matrices[ids])
    return {'position_mm': metric_summary(ep,1000), 'rotation_deg': metric_summary(er,180/np.pi)}


def model_record(model):
    return dict(T_body_tracker=se3_record(model['x']),
                worlds={name:se3_record(value) for name,value in model['worlds'].items()},
                residual_time_offsets_s=model['offsets'],diagnostics=model['diagnostics'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir',type=Path,action='append',required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--marker-diameter-mm',type=float,default=4)
    parser.add_argument('--rigid-body',default='pico_tracker_right_7')
    parser.add_argument('--marker-count',type=int,default=7)
    args=parser.parse_args()
    global BODY,MARKER_COUNT
    BODY=args.rigid_body;MARKER_COUNT=args.marker_count
    if MARKER_COUNT<3:parser.error('At least three markers required')
    sessions=sorted({p.resolve() for p in args.session_dir})
    if len(sessions)<2:
        parser.error('At least two independent recordings are required')
    if args.marker_diameter_mm<=0:
        parser.error('Marker diameter must be positive')
    output=args.output_dir.resolve();output.mkdir(parents=True,exist_ok=True)
    template,record=prepare_template(sessions[0])
    record['source_inputs_only_current_sessions']=True
    record['marker_diameter_mm']=args.marker_diameter_mm
    write_json(output/'new_marker_template.json',record)
    template_checks=[]
    sdk_offsets={}
    for session in sessions:
        other,details=prepare_template(session)
        offset,check=align_templates(template,other)
        sdk_offsets[session.name]=offset
        template_checks.append(dict(session=session.name,native_template=details,**check))
        if check['shape_rms_mm']>.75 or check['second_best_shape_rms_mm']-check['shape_rms_mm']<.5:
            raise ValueError(f'{session.name}: physical layout differs or correspondence is ambiguous; do not pool')
    write_json(output/'template_consistency.json',template_checks)
    datasets=[]
    for session in sessions:
        data=prepare_session(session,template,sdk_offsets[session.name])
        if len(data['train'])<10 or len(data['validation'])<10:
            raise ValueError(f'{session.name}: insufficient training or held-out motion')
        datasets.append(data)
        print(session.name,'train/validation/all',len(data['train']),len(data['validation']),len(data['all']),flush=True)
    block=fit_mount(datasets,'train')
    validation={d['name']:evaluate(d,block,'validation') for d in datasets}
    print('Independent block validation:',json.dumps(validation),flush=True)
    final=fit_mount(datasets,'all')
    individual=[];leave_out=[]
    for data in datasets:
        single=fit_mount([data],'all')
        ep,er=pose_errors(single['x'][None],final['x'][None])
        individual.append(dict(session=data['name'],model=model_record(single),
            difference_from_shared_mm=float(ep[0]*1000),difference_from_shared_deg=float(np.degrees(er[0]))))
        trained=fit_mount([other for other in datasets if other is not data],'all')
        registered=fit_mount([data],'train',fixed_x=trained['x'])
        ep,er=pose_errors(trained['x'][None],final['x'][None])
        leave_out.append(dict(heldout_session=data['name'],model=model_record(trained),
            difference_from_shared_mm=float(ep[0]*1000),difference_from_shared_deg=float(np.degrees(er[0])),
            heldout_odd_blocks=evaluate(data,registered,'validation'),
            heldout_registration='Only training blocks estimate this held-out recording world pose and delay, with mount frozen from other sessions'))
        print('Completed independent held-out recording:',data['name'],flush=True)
    reasons=[]
    if not final['diagnostics']['success']:
        reasons.append('Nonlinear solver did not converge')
    if final['diagnostics']['jacobian_rank']<final['diagnostics']['parameters']:
        reasons.append('Mount/world/time optimization Jacobian is rank deficient')
    if any(e['position_mm']['p95']>30 or e['rotation_deg']['p95']>5 for e in validation.values()):
        reasons.append('Held-out block P95 exceeds 30 mm or 5 deg')
    if any(row['heldout_odd_blocks']['position_mm']['p95']>30 or row['heldout_odd_blocks']['rotation_deg']['p95']>5 for row in leave_out):
        reasons.append('Independent recording held-out P95 exceeds 30 mm or 5 deg')
    if any(abs(t)>=.149 for t in final['offsets'].values()):
        reasons.append('Residual time offset reaches search boundary')
    input_paths=[Path(__file__).resolve(),Path(__file__).with_name('tcp_calibration_io.py').resolve(),
                 Path(__file__).with_name('pico_tracker_validation_core.py').resolve(),
                 Path(__file__).with_name('synchronize_pico_nokov.py').resolve()]
    for session in sessions:
        input_paths += [session/'nokov/nokov_rigid_bodies.csv',session/'nokov/nokov_rigid_body_markers.csv',
                        session/'pico/pico_tracker_poses.csv',session/'nokov/capture_metadata.json',session/'pico/capture_metadata.json']
    # Compatible transform keys for the URDF mapper; only the excited right side is fitted.
    report=dict(schema='pico_nokov_fresh_raw_multisession_v1',status='needs_review' if reasons else 'ok',
        review_reasons=reasons,side='right',tracker_serial=SERIAL,nokov_rigid_body=BODY,
        sessions=[str(p) for p in sessions],marker_diameter_mm=args.marker_diameter_mm,marker_count=MARKER_COUNT,
        transform_convention='T_A_B maps B into A, metres; Tracker device axes use capture FLU remapping',
        equation='N_i(t+delay_i) @ X = Y_i @ P_i(t)',
        previous_installation_transform_used=False,previous_marker_template_used=False,
        previous_sessions_used=False,initialization='Relative-motion rotation SVD and linear translation solve, using only selected current raw sessions',
        T_body_tracker=se3_record(final['x']),T_tracker_body=se3_record(inverse_transform(final['x'])),
        pairs={'right':dict(pico_tracker_serial=SERIAL,nokov_tracker_rigid_body=BODY,T_Bs_Ts=se3_record(final['x']),T_Ts_Bs=se3_record(inverse_transform(final['x'])))},
        new_template=record,template_consistency=template_checks,final_fit=model_record(final),
        heldout_block_fit=model_record(block),heldout_block_metrics=validation,
        individual_recording_fits=individual,leave_one_recording_out=leave_out,
        final_fit_metrics={d['name']:evaluate(d,final,'all') for d in datasets},
        sample_selection='Native observations only; numeric/stale/duplicate/state-code-1 guards, geometry <=0.75 mm, temporal common support across +/-150 ms, no fill. State numbers are retained without naming their SDK semantics.',
        marker_correspondence='Exact Hungarian marker assignment and exact second-best assignment margin; no blind use of raw marker IDs',
        canonical_body_frame='Reference body frame from first selected recording. Per-session SDK body frames are aligned by seven-point geometry before assignment; every frame is reconstructed from raw marker centres in this common frame.',
        validation_protocol='8-second even blocks train; odd blocks held out, 0.5-second edge guards. Final mount refit only after validation. Independent leave-one-recording-out freezes mount while registering held-out world/time using its train blocks.',
        excluded_side='Left Tracker remains nearly stationary in all supplied recordings, so no new left mount is claimed.',
        data_quality={d['name']:dict(native_rows=len(d['n'].rows),native_good_rows=int(d['n'].good.sum()),
            pico_rows=len(d['p'].rows),pico_good_rows=int(d['p'].good.sum()),
            selected_train=len(d['train']),selected_validation=len(d['validation']),selected_all=len(d['all']),
            raw_state_counts=d['raw_states'],host_clock=d['clock']) for d in datasets},
        source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in input_paths})
    write_json(output/'result.json',report)
    # Mapper-compatible current-day marker template, with explicit 4 mm display diameter.
    write_json(output/'marker_template_for_urdf.json',dict(schema='fresh_marker_template_for_urdf_v1',
        marker_diameter_mm=args.marker_diameter_mm,rigid_bodies={BODY:dict(template_marker_positions_body_mm=record['body_positions_mm'])},
        source=str(output/'new_marker_template.json')))
    import csv
    rows=[]
    for d in datasets:
        for row in d['audit']:
            rows.append(dict(session=d['name'],**row))
    fields=sorted({k for row in rows for k in row})
    with (output/'marker_audit.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader();writer.writerows(rows)
    residuals=[]
    for d in datasets:
        for selection,model in [('final_support',final),('heldout_blocks',block)]:
            ids=d['all'] if selection=='final_support' else d['validation']
            n=d['interpolate'](d['pt'][ids]+model['offsets'][d['name']]);p=d['p'].matrices[ids]
            ep,er=pose_errors(n@model['x'],model['worlds'][d['name']]@p)
            for j,index in enumerate(ids):
                residuals.append(dict(session=d['name'],selection=selection,
                    time_s=float((d['p'].host_ns[index]-d['p'].host_ns[0])*1e-9),
                    position_error_mm=float(ep[j]*1000),rotation_error_deg=float(np.degrees(er[j]))))
    with (output/'residuals.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(residuals[0]));writer.writeheader();writer.writerows(residuals)
    np.savez_compressed(output/'native_reconstructions.npz',
        **{d['name']+'__'+key:value for d in datasets for key,value in {
            'native_t':d['nt'],'native_poses':d['n'].matrices,'native_good':d['n'].good,
            'pico_prior_t':d['pt'],'pico_poses':d['p'].matrices,
            'train':d['train'],'validation':d['validation'],'all':d['all']}.items()})
    print('Result:',output/'result.json','status:',report['status'],flush=True)
    print('T_body_tracker',json.dumps(se3_record(final['x'])),flush=True)
    return 0


if __name__=='__main__':
    raise SystemExit(main())
