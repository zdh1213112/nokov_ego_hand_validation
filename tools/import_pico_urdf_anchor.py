#!/usr/bin/env python3
"""Import a user-adjusted right Tracker anchor from the exported preview URDF."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

import numpy as np

from apply_pico_mount_to_urdf import forward_kinematics, origin_matrix
from pico_tracker_validation_core import inverse_transform, se3_record, write_json


def source_path(filename, directory):
    if filename.startswith('file://'):
        parsed=urlparse(filename)
        if parsed.netloc not in ('','localhost'):
            raise ValueError('Remote mesh URI is not supported')
        return Path(unquote(parsed.path)).resolve()
    return (directory/filename).resolve()


def canonical(node,directory):
    attributes=dict(node.attrib)
    if node.tag=='mesh':
        attributes['filename']=str(source_path(attributes['filename'],directory))
    return node.tag,attributes,(node.text or '').strip(),[canonical(c,directory) for c in node]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf',type=Path,required=True)
    parser.add_argument('--previous-dir',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--calibration-json',type=Path,required=True)
    parser.add_argument('--model-dir',type=Path,required=True)
    parser.add_argument('--marker-template-json',type=Path,required=True)
    parser.add_argument('--urdf-suffix',default='_nokov_user_adjusted_20261103')
    args=parser.parse_args()
    imported=args.urdf.resolve();previous=args.previous_dir.resolve();output=args.output_dir.resolve()
    output.mkdir(parents=True,exist_ok=True)
    old_manifest=json.loads((previous/'urdf_mapping.json').read_text())
    binding_path=next((previous/name for name in ['tracker_cad_binding_user_adjusted.json','tracker_cad_binding_initial.json','tracker_cad_binding_photo_anchor.json']if (previous/name).is_file()),None)
    if binding_path is None:
        raise ValueError('No prior CAD binding JSON found')
    binding=json.loads(binding_path.read_text())
    previous_binding=copy.deepcopy(binding)
    current_layout='cad_anchor' in binding['pairs']['right']
    baseline=Path(old_manifest['sides']['right']['derived_urdf'])
    old_tree=ET.parse(baseline).getroot();tree=ET.parse(imported).getroot()
    # Preview exports change only this fixed CAD binding, plus mesh URI spelling.
    joint_name='right_pico_to_tracker_flu_joint'
    for tag in ['link','joint','material']:
        original=old_tree.findall(tag);received=tree.findall(tag)
        if len(original)!=len(received):
            raise ValueError(f'Unexpected {tag} count in imported file')
        for old in original:
            node=tree.find(f"{tag}[@name='{old.get('name')}']")
            if node is None:
                raise ValueError(f'Missing {tag} {old.get("name")}')
            if tag=='joint' and old.get('name')==joint_name:
                continue
            if canonical(old,baseline.parent)!=canonical(node,imported.parent):
                raise ValueError(f'Unexpected change outside anchor joint: {old.get("name")}')
    selected=tree.find(f"joint[@name='{joint_name}']")
    if selected.get('type')!='fixed' or selected.find('parent').get('link')!='right_pico_link' or selected.find('child').get('link')!='right_tracker_flu_link':
        raise ValueError('Unexpected anchor parent/child linkage')
    C=origin_matrix(selected.find('origin'))
    old_pair=copy.deepcopy(binding['pairs']['right']);C0=np.array(old_pair['T_pico_tracker']['matrix'])
    calibration=json.loads(args.calibration_json.read_text())
    marker_editor='canonical_body_frame' in calibration
    rotation_changed=not np.allclose(C[:3,:3],C0[:3,:3],atol=1e-11)
    if rotation_changed and not marker_editor:
        raise ValueError('The position-only preview export unexpectedly changes orientation')
    X=np.array(calibration['pairs']['right']['T_Bs_Ts']['matrix'])
    frames=forward_kinematics(tree)
    assert np.allclose(inverse_transform(frames['right_nokov_tracker_rigid_link'])@frames['right_tracker_flu_link'],X,atol=1e-11)
    B=C@inverse_transform(X)
    source_hash=hashlib.sha256(imported.read_bytes()).hexdigest()
    shutil.copyfile(imported,output/'user_export_original.urdf')
    for asset in ['reference_photo.png','reference_layout.svg']:
        if (previous/asset).exists():shutil.copyfile(previous/asset,output/asset)
    right=binding['pairs']['right']
    right['T_pico_tracker_before_user_adjustment']=se3_record(C0)
    right['T_pico_tracker']=se3_record(C)
    right['T_tracker_legacy_tcp_before_user_adjustment']=right['T_tracker_legacy_tcp']
    Flegacy=inverse_transform(C)@C0@np.array(old_pair['T_tracker_legacy_tcp']['matrix'])
    Fcurrent=inverse_transform(frames['right_tracker_flu_link'])@frames['right_eef_link']
    right['T_tracker_legacy_tcp']=se3_record(Flegacy)
    right['T_tracker_current_URDF_tcp']=se3_record(Fcurrent)
    anchor=right['cad_anchor' if current_layout else 'photo_anchor']
    anchor.setdefault('initial_origin_before_user_adjustment_xyz_m',anchor['CAD_body_origin_xyz_m'])
    anchor['CAD_body_origin_xyz_m']=B[:3,3].tolist()
    anchor['T_pico_body_after']=se3_record(B)
    anchor['CAD_origin_status']='User-confirmed CAD point from exported URDF; not independently metrologically validated'
    anchor['position_selection']='Imported verbatim from user-exported right_pico_to_tracker_flu_joint'
    anchor['sphere_centre_stand_off_m']=None
    anchor['stand_off_status']='URDF records final sphere centre; prior point-picking height cannot be recovered and is not assumed'
    anchor['imported_urdf']=str(imported)
    anchor['imported_urdf_sha256']=source_hash
    binding['status']='user_adjusted_CAD_anchor_not_hardware_calibration'
    binding['method']='Read user-exported T_pico_tracker; recover T_pico_body=T_pico_tracker @ inverse(T_body_tracker); recompute Tracker-to-TCP candidates without changing runtime parameters.'
    binding['assumption']='Right CAD device pose imported from user-adjusted URDF. The measured body-to-Tracker calibration and unfitted sides are unchanged.'
    rotation_zh='朝向已按导出文件更新' if rotation_changed else '朝向保持'
    binding['viewer_subtitle']='右侧：已导入用户确认点位；'+rotation_zh+'；实体不透明'
    binding['description_zh']='CAD 设备位姿直接读取用户导出的 URDF，替换上一版 CAD 初值。'+rotation_zh+'；采集刚体↔Tracker 外参保持，设备原点和 TCP 候选重新计算。球尺寸保持前版定义，其他侧不改。'
    binding['source_sha256'][str(imported)]=source_hash
    binding['source_sha256'][str((output/'user_export_original.urdf').resolve())]=source_hash
    write_json(output/binding_path.name,binding)
    write_json(output/'tracker_cad_binding_user_adjusted.json',binding)
    if marker_editor:
        write_json(output/'tracker_cad_binding_initial.json',binding)
    suffix=args.urdf_suffix
    side_args=[v for side in old_manifest['sides']for v in ['--side',side]]
    diameter=old_manifest.get('marker_diameter_mm',6)
    subprocess.run([sys.executable,str(Path(__file__).with_name('apply_pico_mount_to_urdf.py')),
        '--model-dir',str(args.model_dir),'--calibration-json',str(args.calibration_json),
        '--marker-template-json',str(args.marker_template_json),
        '--tracker-binding-json',str(output/'tracker_cad_binding_user_adjusted.json'),
        '--urdf-suffix',suffix,'--marker-diameter-mm',str(diameter),*side_args,'--output-dir',str(output)],check=True)
    result=dict(status=binding['status'],reference_frame='right_pico_link',
        imported_urdf=str(imported),imported_urdf_sha256=source_hash,
        right_NOKOV_origin_mm=(B[:3,3]*1000).tolist(),right_Tracker_origin_mm=(C[:3,3]*1000).tolist(),
        position_change_from_previous_anchor_mm=((C[:3,3]-C0[:3,3])*1000).tolist(),
        marker_diameter_mm=diameter,
        T_pico_NOKOV_body=se3_record(B),T_pico_tracker=se3_record(C),
        T_body_tracker=se3_record(X),T_tracker_current_URDF_tcp=se3_record(Fcurrent),
        T_tracker_legacy_tcp=se3_record(Flegacy),rotation_changed=rotation_changed,left_changed=False,
        runtime_configuration_changed=False,derived_right_urdf=str(args.model_dir.resolve()/'urdf'/('taccap_g1_master_right'+suffix+'.urdf')))
    write_json(output/'result.json',result)
    # Reuse the already browser-tested photo comparison viewer with updated labels.
    builder_name='build_adjustment_viewer.py' if current_layout else 'build_photo_viewer.py'
    if marker_editor:
        subprocess.run([sys.executable,str(Path(__file__).with_name('build_pico_marker_adjustment.py')),
            '--mapping-dir',str(output)],check=True)
        script=None
    else:
        script=(previous/builder_name).read_text()
    replacements=({
        '1103 数据重新求解 · CAD 点位待确认':'1103 新布局 · 用户确认点位已导入',
        '恢复1103初始值':'恢复已导入的确认值',
        '位置来源：1103 新标定 + CAD 初值，可手动调整':'位置来源：已导入用户确认的 1103 CAD 点位',
        '新安装外参和 Marker 点位均来自 1103 四组原始数据。CAD 显示初值沿用你此前微调的 Tracker 设备位置，再用新安装矩阵推回新 B 原点；未沿用旧 B 原点。可继续点选微调并导出右侧 URDF。微调改变 CAD 绑定，不改本次数据求得的相对外参。':
        '当前球心位置直接读取你确认的 1103 导出 URDF，已替换原 CAD 初值；新布局与 4 mm Marker 保持。旋转及四组数据联合外参不变。本次 CAD 点位更新不会改变独立验证中的跟踪误差。'} if current_layout else {
        '照片辅助预览 · 不是毫米级标定':'用户微调已导入 · 尚未实测验收',
        '恢复照片估计初值':'恢复已导入的微调值',
        '位置来源：照片估计或手动选点':'位置来源：已导入用户微调 URDF',
        '初值取照片所示底座耳位：CAD X=-25 mm、Y=0 mm，Z 为网格表面加示意球心高度。照片没有提供该点的实测 3D 坐标。当前只改位置，朝向沿用历史 CAD 桥接；原采集安装外参不变，左侧不改。':
        '当前点位直接来自你导出的 URDF，已替换原照片估计初值。球心的 CAD 坐标以该文件为准；轴向沿用历史 CAD 桥接。采集安装外参不变、左侧不改，尚未进行硬件精度验收。'})
    if script is not None:
        for old,new in replacements.items():
            if old not in script and new not in script:
                raise ValueError(f'Viewer template changed: {old}')
            script=script.replace(old,new)
        (output/builder_name).write_text(script)
        subprocess.run([sys.executable,str(output/builder_name)],check=True)
    # Verify generated URDF equals the user's imported transform, including orientation.
    generated=ET.parse(result['derived_right_urdf']).getroot()
    actual=origin_matrix(generated.find(f"joint[@name='{joint_name}']/origin"))
    assert np.allclose(actual,C,atol=1e-12)
    if 'left' in binding['pairs']:
        assert np.allclose(np.array(binding['pairs']['left']['T_pico_tracker']['matrix']),
                           np.array(previous_binding['pairs']['left']['T_pico_tracker']['matrix']))
    assert np.allclose(frames['right_tracker_flu_link']@Fcurrent,frames['right_eef_link'],atol=1e-11)
    assert np.allclose(C@Flegacy,C0@np.array(old_pair['T_tracker_legacy_tcp']['matrix']),atol=1e-11)
    assert hashlib.sha256(imported.read_bytes()).hexdigest()==source_hash
    write_json(output/'verification.json',dict(status='passed',checks=[
        'Only CAD binding fixed joint changed in imported URDF; model, materials and mesh resources verified',
        'Generated anchor transform equals user export',
        'Capture mount extrinsic unchanged',
        'CAD rotation matches user export; all unfitted sides unchanged',
        'Current URDF TCP and legacy TCP chains both close',
        'External user file preserved byte-for-byte; exact copy archived']))
    with (output/'README_zh.md').open('a') as stream:
        stream.write('\n## 用户微调导入\n\n')
        stream.write(f'来源：`{imported}`，SHA256：`{source_hash}`。\n\n')
        stream.write('右侧 NOKOV 球心原点 / right_pico_link（mm）：'+str(result['right_NOKOV_origin_mm'])+'。\n\n')
        stream.write('右侧 Tracker 原点 / right_pico_link（mm）：'+str(result['right_Tracker_origin_mm'])+'。\n\n')
        viewer='right_tracker_adjustment.html' if current_layout else 'right_photo_anchor_comparison.html'
        stream.write(f'[导入结果与 TCP 候选](result.json)；[已导入确认点位的微调页]({viewer})。\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
