#!/usr/bin/env python3
"""Independent recording validation with the saved body/Tracker mount frozen."""
import argparse
from collections import Counter
import csv
import hashlib
import itertools
import json
from pathlib import Path
import re

import numpy as np

from calibrate_pico_tracker_nokov_fresh_raw import (
    prepare_template,prepare_session,fit_mount,model_record,evaluate,
)
from pico_tracker_validation_core import pose_errors,metric_summary,write_json


def registration_record(model):
    # SciPy 1.8's quaternion serializer needs a writable buffer; fitting keeps X read-only.
    record=dict(model)
    record['x']=np.array(model['x'],copy=True)
    return model_record(record)


def support_errors(data,model):
    q=data['pt']+model['offsets'][data['name']]
    bracket=np.searchsorted(data['nt'],q)
    inside=(bracket>0)&(bracket<len(data['nt']))
    hi=np.clip(bracket,1,len(data['nt'])-1);lo=hi-1
    native=data['n'].good[lo]&data['n'].good[hi]
    native&=(data['nt'][hi]-data['nt'][lo])<=.05
    # Include numerical PICO jumps and non-1 states in the full-record diagnostic.
    numeric=np.array([not (reason-{'confidence_guard','jump_guard'}) for reason in data['p'].reasons])
    all_support=inside&native&numeric
    quality=all_support&data['p'].good
    ids=np.flatnonzero(all_support)
    n=data['interpolate'](q[ids]);pred=model['worlds'][data['name']]@data['p'].matrices[ids]
    truth=n@model['x']
    ep,er=pose_errors(truth,pred)
    position=np.full(len(q),np.nan);rotation=np.full(len(q),np.nan)
    position[ids]=ep*1000;rotation[ids]=np.degrees(er)
    return dict(all=all_support,quality=quality,position=position,rotation=rotation,
                native_poses=n,predicted=pred,truth=truth,ids=ids,target_nokov_time=q)


def summary(errors,mask):
    mask=mask&np.isfinite(errors['position'])&np.isfinite(errors['rotation'])
    if not mask.any():return dict(count=0)
    return dict(count=int(mask.sum()),position_mm=metric_summary(errors['position'][mask]),
                rotation_deg=metric_summary(errors['rotation'][mask]))


def contact_intervals(path,origin):
    intervals=[];active={};counts=Counter()
    with path.open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            m=re.fullmatch(r'(left|right)_pivot_pose(\d+)_(start|end)',row.get('note',''))
            if not m:continue
            side,label,kind=m.groups();key=(side,label);stamp=int(row['perf_ns'])
            if kind=='start':active[key]=stamp
            elif key in active:
                counts[key]+=1
                intervals.append(dict(event_side=side,label=label,occurrence=counts[key],
                    start_s=(active.pop(key)-origin)*1e-9,end_s=(stamp-origin)*1e-9))
    return intervals


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-dir',type=Path,required=True)
    parser.add_argument('--calibration-json',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path)
    args=parser.parse_args()
    session=args.session_dir.resolve();calibration=args.calibration_json.resolve()
    cal_hash=hashlib.sha256(calibration.read_bytes()).hexdigest();cal=json.loads(calibration.read_text())
    if str(session) in cal['sessions']:
        raise ValueError('Validation recording was used in calibration')
    output=(args.output_dir or session/'evaluation/fixed_mount_1103_validation').resolve()
    output.mkdir(parents=True,exist_ok=True)
    X=np.array(cal['T_body_tracker']['matrix']);frozen=X.copy();X.setflags(write=False)
    template=np.array([cal['new_template']['body_positions_mm'][str(i)]for i in range(1,6)])
    diagnostic,template_info=prepare_template(session)
    permutations=np.array(list(itertools.permutations(range(5))))
    local=np.sqrt(np.mean(np.sum((diagnostic[permutations]-template[None])**2,axis=2),axis=1))
    best=int(np.argmin(local))
    compatibility=dict(reference_template_source=str(calibration),
        validation_native_diagnostic_template=template_info,
        best_permutation_to_calibration=(permutations[best]+1).tolist(),
        body_local_rms_difference_mm=float(local[best]),
        validation_template_used_to_redefine_reference=False)
    if local[best]>1:
        write_json(output/'template_compatibility.json',compatibility)
        raise ValueError('Validation rigid-body definition differs from calibration by >1 mm; mount cannot be reused')
    data=prepare_session(session,template)
    print('Native good:',int(data['n'].good.sum()),'/',len(data['n'].rows),
          'PICO good:',int(data['p'].good.sum()),'/',len(data['p'].rows),
          'motion train/held-out:',len(data['train']),len(data['validation']),flush=True)
    if len(data['train'])<10 or len(data['validation'])<10:
        raise ValueError('Not enough disjoint registration and validation motion')
    # Optimizer has exactly seven parameters: world pose (6) and residual delay (1).
    # fixed_x eliminates all six installation parameters from the optimization vector.
    model=fit_mount([data],'train',fixed_x=X)
    assert np.array_equal(model['x'],frozen)
    assert model['diagnostics']['parameters']==7
    errors=support_errors(data,model)
    t=(data['p'].host_ns-data['p'].host_ns[0])*1e-9
    interior=(t%8>=.5)&(t%8<7.5);odd=(np.floor(t/8).astype(int)%2)==1
    held_motion=np.zeros(len(t),bool);held_motion[data['validation']]=True
    train_motion=np.zeros(len(t),bool);train_motion[data['train']]=True
    metrics=dict(registration_motion=evaluate(data,model,'train'),
        heldout_motion=evaluate(data,model,'validation'),
        heldout_quality_dense=summary(errors,errors['quality']&interior&odd),
        all_quality_dense=summary(errors,errors['quality']),
        all_raw_states_with_valid_nokov=summary(errors,errors['all']))
    state_metrics=[]
    codes=np.array([row['tracker_confidence'] for row in data['p'].rows])
    for code in sorted(set(codes)):
        selected=errors['all']&(codes==code)
        xyz=data['p'].matrices[:, :3,3];exact=np.r_[False,np.all(np.diff(xyz,axis=0)==0,axis=1)]
        state_metrics.append(dict(raw_state_code=code,total_raw_rows=int(np.sum(codes==code)),
            evaluated=summary(errors,selected),
            exact_position_hold_step_percent=float(np.mean(exact[codes==code])*100),
            interpretation='Raw state code, no sender SDK state name inferred'))
    contacts=[]
    for interval in contact_intervals(session/'nokov/events.csv',int(data['p'].host_ns[0])):
        selected=(t>=interval['start_s']+.25)&(t<=interval['end_s']-.25)
        contacts.append(dict(**interval,qualified=summary(errors,selected&errors['quality']),
                             all_states=summary(errors,selected&errors['all'])))
    # Registration sensitivity: invert the block roles, with the same X still frozen.
    reverse=fit_mount([data],'validation',fixed_x=X)
    yp,yr=pose_errors(model['worlds'][data['name']][None],reverse['worlds'][data['name']][None])
    sensitivity=dict(reverse_registration=registration_record(reverse),
        opposite_fold_motion_metrics=evaluate(data,reverse,'train'),
        world_alignment_difference_mm=float(yp[0]*1000),world_alignment_difference_deg=float(np.degrees(yr[0])),
        residual_delay_difference_ms=float((model['offsets'][data['name']]-reverse['offsets'][data['name']])*1000))
    gate=lambda metric:metric.get('count',metric.get('position_mm',{}).get('count',0))>0 and metric['position_mm']['p95']<=30 and metric['rotation_deg']['p95']<=5
    quality_pass=gate(metrics['heldout_motion']) and gate(metrics['heldout_quality_dense'])
    registration_ok=model['diagnostics']['success'] and model['diagnostics']['jacobian_rank']==7 and abs(model['offsets'][data['name']])<.149
    all_state_pass=gate(metrics['all_raw_states_with_valid_nokov'])
    sources=[calibration,Path(__file__).resolve(),Path(__file__).with_name('calibrate_pico_tracker_nokov_fresh_raw.py').resolve(),
        session/'nokov/nokov_rigid_bodies.csv',session/'nokov/nokov_rigid_body_markers.csv',
        session/'pico/pico_tracker_poses.csv',session/'nokov/events.csv']
    report=dict(schema='pico_fixed_mount_independent_recording_validation_v1',
        status='pass_on_qualified_support' if quality_pass and registration_ok else 'needs_review',
        side='right',tracker_serial='PC2310MLL6151686G',nokov_rigid_body='pico_tracker_right',
        validation_session=str(session),calibration_json=str(calibration),calibration_sha256=cal_hash,
        validation_session_in_calibration=False,mount_refitted=False,fixed_T_body_tracker=cal['T_body_tracker'],
        evaluated_quantity='Time-aligned Tracker pose closure with independent NOKOV reconstruction; no CAD or TCP transform enters this test.',
        protocol='Existing marker template and mount frozen. Even 8 s motion blocks estimate only world pose and residual time delay (7 parameters); odd blocks held out. Edges guarded by 0.5 s; no residual-driven sample rejection.',
        marker_geometry=compatibility,registration=registration_record(model),metrics=metrics,state_metrics=state_metrics,
        contacts=contacts,event_label_note='Event text says left_pivot; these are only time windows. All evaluated poses are pinned to the right serial and NOKOV right body.',
        sensitivity=sensitivity,criteria=dict(position_p95_mm_max=30,rotation_p95_deg_max=5),
        qualified_support_pass=bool(quality_pass and registration_ok),all_states_pass=bool(all_state_pass),
        coverage=dict(raw_pico_rows=len(data['p'].rows),pico_state_guard_good_rows=int(data['p'].good.sum()),
            native_nokov_rows=len(data['n'].rows),native_nokov_good_rows=int(data['n'].good.sum()),
            numerical_overlap_with_valid_nokov=int(errors['all'].sum()),quality_overlap=int(errors['quality'].sum()),
            heldout_quality_rows=int(np.sum(errors['quality']&interior&odd)),
            registration_motion_rows=len(data['train']),heldout_motion_rows=len(data['validation']),
            raw_state_counts=data['raw_states']),
        limits='Closure consistency is not independent absolute metrological certification of the mount. TCP tip geometry and shared CAD offsets are not estimated here.',
        source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    write_json(output/'result.json',report)
    fields=['time_s','state_code','quality_support','heldout_block','registration_motion','heldout_motion',
            'position_error_mm','rotation_error_deg','truth_x_m','truth_y_m','truth_z_m','predicted_x_m','predicted_y_m','predicted_z_m']
    with (output/'frame_metrics.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for j,i in enumerate(errors['ids']):
            row=dict(time_s=float(t[i]),state_code=codes[i],quality_support=int(errors['quality'][i]),
                heldout_block=int(interior[i]&odd[i]),registration_motion=int(train_motion[i]),heldout_motion=int(held_motion[i]),
                position_error_mm=float(errors['position'][i]),rotation_error_deg=float(errors['rotation'][i]))
            for k,axis in enumerate('xyz'):
                row['truth_'+axis+'_m']=float(errors['truth'][j,k,3]);row['predicted_'+axis+'_m']=float(errors['predicted'][j,k,3])
            writer.writerow(row)
    audit_fields=sorted({key for row in data['audit'] for key in row})
    with (output/'marker_audit.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=audit_fields);writer.writeheader();writer.writerows(data['audit'])
    np.savez_compressed(output/'reconstruction.npz',native_t=data['nt'],native_poses=data['n'].matrices,
        native_good=data['n'].good,pico_prior_t=data['pt'],pico_poses=data['p'].matrices,
        pico_host_ns=data['p'].host_ns,train=data['train'],validation=data['validation'])
    assert np.array_equal(X,frozen)
    assert hashlib.sha256(calibration.read_bytes()).hexdigest()==cal_hash
    write_json(output/'verification.json',dict(status='passed',checks=[
        'Validation recording absent from calibration inputs','Mount matrix held read-only and unchanged',
        'Registration optimizer contains only 7 world/time parameters','Original calibration file SHA256 unchanged',
        'Existing calibration marker template used unchanged; raw validation template diagnostic only']))
    print('Qualified held-out motion:',json.dumps(metrics['heldout_motion']),flush=True)
    print('Qualified dense held-out:',json.dumps(metrics['heldout_quality_dense']),flush=True)
    print('All raw states:',json.dumps(metrics['all_raw_states_with_valid_nokov']),flush=True)
    print('Status:',report['status'],'all-state pass:',all_state_pass,'report:',output/'result.json',flush=True)


if __name__=='__main__':main()
