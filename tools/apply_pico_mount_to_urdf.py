#!/usr/bin/env python3
"""Add calibrated Tracker/NOKOV frames and marker centres to TacCap master URDFs.

An optional explicit CAD/device binding replaces the original identity preview.
Original asset entrypoints and meshes are preserved.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from scipy.spatial.transform import Rotation

from pico_tracker_validation_core import inverse_transform, se3_record, write_json


def origin_matrix(origin):
    matrix=np.eye(4)
    if origin is not None:
        matrix[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
        matrix[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return matrix


def fixed_joint(robot, name, parent, child, matrix):
    joint=ET.SubElement(robot,'joint',name=name,type='fixed')
    ET.SubElement(joint,'parent',link=parent)
    ET.SubElement(joint,'child',link=child)
    ET.SubElement(joint,'origin',xyz=' '.join(f'{v:.14g}' for v in matrix[:3,3]),
                  rpy=' '.join(f'{v:.14g}' for v in Rotation.from_matrix(matrix[:3,:3]).as_euler('xyz')))
    return joint


def forward_kinematics(robot):
    links={x.get('name') for x in robot.findall('link')}
    joints=robot.findall('joint')
    roots=links-{x.find('child').get('link') for x in joints}
    if len(roots)!=1:
        raise ValueError(f'Expected one URDF root; got {roots}')
    frames={roots.pop():np.eye(4)}
    while len(frames)<len(links):
        before=len(frames)
        for joint in joints:
            parent=joint.find('parent').get('link');child=joint.find('child').get('link')
            if parent in frames and child not in frames:
                # Both source finger joints are shown at their closed q=0 position.
                frames[child]=frames[parent]@origin_matrix(joint.find('origin'))
        if len(frames)==before:
            raise ValueError('Disconnected or cyclic URDF')
    return frames


def read_stl(path, max_triangles=10000):
    blob=path.read_bytes()
    count=struct.unpack_from('<I',blob,80)[0]
    if len(blob)!=84+count*50:
        raise ValueError(f'Expected binary STL: {path}')
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
    points=np.frombuffer(blob,dtype=dtype,offset=84,count=count)['vertices'].reshape(-1,3).astype(float)
    vertices,indices=np.unique(points,axis=0,return_inverse=True)
    faces=indices.reshape(-1,3)
    grid=0.
    # Viewer-only vertex clustering. Source CAD/URDF geometry is never changed.
    for trial in [.00035,.0005,.0007,.001,.0012]:
        if len(faces)<=max_triangles:
            break
        cells=np.rint(points/trial).astype(np.int64)
        _,labels=np.unique(cells,axis=0,return_inverse=True)
        counts=np.bincount(labels)
        vertices=np.column_stack([np.bincount(labels,weights=points[:,i])/counts for i in range(3)])
        faces=labels.reshape(-1,3)
        faces=faces[(faces[:,0]!=faces[:,1])&(faces[:,1]!=faces[:,2])&(faces[:,0]!=faces[:,2])]
        _,keep=np.unique(np.sort(faces,axis=1),axis=0,return_index=True)
        faces=faces[np.sort(keep)]
        grid=trial
    return vertices,faces,dict(source_triangles=count,display_triangles=len(faces),display_grid_m=grid)


def marker_sphere(radius, rings=8, segments=16):
    """Metric sphere primitive; radius uses the same units as displayed vertices."""
    vertices=[[0.,0.,radius]]
    for i in range(1,rings):
        theta=np.pi*i/rings
        for j in range(segments):
            phi=2*np.pi*j/segments
            vertices.append([radius*np.sin(theta)*np.cos(phi),radius*np.sin(theta)*np.sin(phi),radius*np.cos(theta)])
    south=len(vertices);vertices.append([0.,0.,-radius]);faces=[]
    for j in range(segments):
        faces.append([0,1+j,1+(j+1)%segments])
    for i in range(rings-2):
        for j in range(segments):
            a=1+i*segments+j;b=1+i*segments+(j+1)%segments;c=a+segments;d=b+segments
            faces.extend([[a,c,b],[b,c,d]])
    last=1+(rings-2)*segments
    for j in range(segments):
        faces.append([last+j,south,last+(j+1)%segments])
    return np.array(vertices),np.array(faces)


def build(args):
    project=Path(__file__).resolve().parents[1]
    model=args.model_dir.resolve();output=args.output_dir.resolve()
    output.mkdir(parents=True,exist_ok=True)
    calibration=json.loads(args.calibration_json.read_text())
    binding=json.loads(args.tracker_binding_json.read_text()) if args.tracker_binding_json else None
    templates=json.loads(args.marker_template_json.read_text())['rigid_bodies']
    display=np.diag([1.,-1.,-1.])
    colors=['#e34343','#289b58','#3879d5']
    sides=args.side or ['left','right']
    fig=make_subplots(rows=1,cols=len(sides),specs=[[dict(type='scene') for _ in sides]],
                     subplot_titles=[('左' if s=='left' else '右')+'主夹爪 + Tracker / NOKOV 刚体系' for s in sides])
    manifest=dict(status=binding.get('status','preview_legacy_CAD_binding_needs_hardware_review') if binding else 'preview_coordinate_binding_assumed',calibration_status=calibration['status'],
        assumption=binding['assumption'] if binding else 'URDF <side>_pico_link equals calibrated Tracker FLU frame; explicitly authorized preview assumption, not independently measured.',
        equation='T_model_body = T_model_pico @ T_pico_tracker @ inverse(T_body_tracker)',
        tracker_binding_source=str(args.tracker_binding_json.resolve()) if args.tracker_binding_json else None,
        source_calibration=str(args.calibration_json.resolve()),source_marker_template=str(args.marker_template_json.resolve()),
        joints='Finger q=0, closed',length_unit='metre in URDF; millimetre in viewer',
        marker_visual=f'Measured marker centres; sphere diameter {args.marker_diameter_mm:g} mm.',
        marker_diameter_mm=args.marker_diameter_mm,
        viewer_display='Rotate display coordinates 180 deg about X; original X toward viewer, Y left, Z down; original coordinate tick labels retained.',
        sides={},source_sha256={})
    bounds=[]
    for col,side in enumerate(sides,1):
        source=model/'urdf'/f'taccap_g1_master_{side}.urdf'
        original=source.read_bytes();robot=ET.fromstring(original)
        frames=forward_kinematics(robot)
        pico=f'{side}_pico_link';tracker=f'{side}_tracker_flu_link';body=f'{side}_nokov_tracker_rigid_link'
        x=np.array(calibration['pairs'][side]['T_Bs_Ts']['matrix'])
        pico_from_tracker=np.array(binding['pairs'][side]['T_pico_tracker']['matrix']) if binding else np.eye(4)
        tracker_from_body=inverse_transform(x)
        ET.SubElement(robot,'link',name=tracker)
        fixed_joint(robot,f'{side}_pico_to_tracker_flu_joint',pico,tracker,pico_from_tracker)
        ET.SubElement(robot,'link',name=body)
        body_joint=fixed_joint(robot,f'{side}_tracker_to_nokov_rigid_joint',tracker,body,tracker_from_body)
        robot.insert(0,ET.Comment('PREVIEW: '+binding.get('status','legacy CAD/device bridge; hardware axis correspondence needs review') if binding else 'PREVIEW: pico_link is assumed equal to Tracker FLU. Calibration status needs_review.'))
        body_name=calibration['pairs'][side].get('nokov_tracker_rigid_body','pico_tracker_'+side)
        marker_template=templates[body_name]['template_marker_positions_body_mm']
        marker_body=[];marker_ids=[]
        material=ET.SubElement(robot,'material',name=f'{side}_nokov_marker_purple')
        ET.SubElement(material,'color',rgba='0.65 0.25 0.8 1')
        for marker_id,position in sorted(marker_template.items(),key=lambda item:int(item[0])):
            marker_body.append(position);marker_ids.append(marker_id)
            link=ET.SubElement(robot,'link',name=f'{side}_nokov_marker_{marker_id}')
            visual=ET.SubElement(link,'visual')
            ET.SubElement(ET.SubElement(visual,'geometry'),'sphere',radius=f'{args.marker_diameter_mm/2000:.12g}')
            ET.SubElement(visual,'material',name=f'{side}_nokov_marker_purple')
            t=np.eye(4);t[:3,3]=np.array(position)*.001
            fixed_joint(robot,f'{side}_nokov_marker_{marker_id}_joint',body,link.get('name'),t)
        target=source.with_name(source.stem+args.urdf_suffix+'.urdf')
        ET.indent(robot,space='  ')
        ET.ElementTree(robot).write(target,encoding='utf-8',xml_declaration=True)
        # Read back the serialized URDF and verify the actual parent-child transform.
        reread=ET.parse(target).getroot();new_frames=forward_kinematics(reread)
        actual=np.linalg.inv(new_frames[body])@new_frames[tracker]
        assert np.allclose(actual,x,atol=1e-11)
        assert np.allclose(new_frames[pico],frames[pico])
        assert source.read_bytes()==original
        root_to_tracker=inverse_transform(frames[pico]@pico_from_tracker)
        geometry=[]
        local_bounds=[]
        for link in ET.fromstring(original).findall('link'):
            name=link.get('name')
            for visual in link.findall('visual'):
                mesh=visual.find('geometry/mesh')
                if mesh is None:
                    continue
                mesh_path=(source.parent/mesh.get('filename')).resolve()
                vertices,faces,stats=read_stl(mesh_path)
                scale=np.fromstring(mesh.get('scale','1 1 1'),sep=' ')
                t=root_to_tracker@frames[name]@origin_matrix(visual.find('origin'))
                vertices=(vertices*scale)@t[:3,:3].T+t[:3,3]
                local_bounds.append(vertices*1000)
                shown=vertices@display.T*1000
                color='#e9a13c' if name==pico else ('#899fb7' if 'camera' in name else '#aeb6c2')
                fig.add_trace(go.Mesh3d(x=shown[:,0].tolist(),y=shown[:,1].tolist(),z=shown[:,2].tolist(),
                    i=faces[:,0].tolist(),j=faces[:,1].tolist(),k=faces[:,2].tolist(),
                    color=color,opacity=1.0,name=name,
                    flatshading=False,lighting=dict(ambient=.55,diffuse=.75,roughness=.8),
                    hoverinfo='name',showlegend=col==1,meta=dict(cad_geometry=True)),row=1,col=col)
                manifest['source_sha256'][str(mesh_path)]=hashlib.sha256(mesh_path.read_bytes()).hexdigest()
                geometry.append(dict(link=name,path=str(mesh_path),**stats))
        for name,t,dash in [('Tracker T',np.eye(4),'solid'),('NOKOV B',tracker_from_body,'dash')]:
            for axis,color in enumerate(colors):
                points=np.stack([t[:3,3],t[:3,3]+.032*t[:3,axis]])
                shown=points@display.T*1000
                fig.add_trace(go.Scatter3d(x=shown[:,0].tolist(),y=shown[:,1].tolist(),z=shown[:,2].tolist(),
                    mode='lines+markers+text',line=dict(color=color,width=7,dash=dash),
                    marker=dict(size=3,color=color),text=['',f'{name} {"XYZ"[axis]}'],
                    textposition='top center',name=f'{name} {"XYZ"[axis]}',showlegend=col==1),row=1,col=col)
        marker_body=np.asarray(marker_body)*.001
        marker_tracker=marker_body@tracker_from_body[:3,:3].T+tracker_from_body[:3,3]
        shown=marker_tracker@display.T*1000
        sphere_vertices,sphere_faces=marker_sphere(args.marker_diameter_mm/2)
        vertices=np.concatenate([sphere_vertices+point for point in shown])
        faces=np.concatenate([sphere_faces+i*len(sphere_vertices) for i in range(len(shown))])
        fig.add_trace(go.Mesh3d(x=vertices[:,0].tolist(),y=vertices[:,1].tolist(),z=vertices[:,2].tolist(),
            i=faces[:,0].tolist(),j=faces[:,1].tolist(),k=faces[:,2].tolist(),color='#a64bcd',opacity=1,
            name=f'NOKOV Marker 球（直径 {args.marker_diameter_mm:g} mm）',showlegend=col==1,
            meta=dict(fixed_marker_geometry=True,diameter_mm=args.marker_diameter_mm)),row=1,col=col)
        fig.add_trace(go.Scatter3d(x=shown[:,0].tolist(),y=shown[:,1].tolist(),z=shown[:,2].tolist(),
            mode='text',text=['M'+i for i in marker_ids],
            textposition='top center',name='NOKOV Marker 中心',showlegend=col==1),row=1,col=col)
        segment=np.stack([np.zeros(3),tracker_from_body[:3,3]])@display.T*1000
        fig.add_trace(go.Scatter3d(x=segment[:,0].tolist(),y=segment[:,1].tolist(),z=segment[:,2].tolist(),
            mode='lines',line=dict(color='#a64bcd',width=5,dash='dot'),name='Tracker 到刚体原点',showlegend=col==1),row=1,col=col)
        all_points=np.concatenate(local_bounds+[marker_tracker*1000])
        center=(all_points.min(0)+all_points.max(0))/2
        radius=np.ptp(all_points,axis=0).max()*.58
        bounds.append((center,radius))
        manifest['source_sha256'][str(source)]=hashlib.sha256(original).hexdigest()
        manifest['sides'][side]=dict(source_urdf=str(source),derived_urdf=str(target),
            viewer_scene='scene' if col==1 else f'scene{col}',
            tracker_link=tracker,rigid_body_link=body,tracker_parent=pico,
            T_pico_tracker=se3_record(pico_from_tracker),
            T_tracker_nokov_body=se3_record(tracker_from_body),T_nokov_body_tracker=se3_record(x),
            T_model_nokov_body=se3_record(new_frames[body]),
            urdf_joint_xyz_m=tracker_from_body[:3,3].tolist(),
            urdf_joint_rpy_rad=Rotation.from_matrix(tracker_from_body[:3,:3]).as_euler('xyz').tolist(),
            marker_centres_body_mm=marker_template,geometry=geometry,
            validation='Reloaded URDF: inverse(T_model_body) @ T_model_tracker reproduces calibrated T_body_tracker to 1e-11; original source untouched.')
    camera=dict(eye=dict(x=2.4,y=0,z=0),up=dict(x=0,y=0,z=1),center=dict(x=0,y=0,z=0))
    ticks=np.arange(-500,501,25)
    def scene(center,radius):
        c=center@display.T
        return dict(camera=camera,aspectmode='cube',
            xaxis=dict(title='Tracker X 朝向你 (mm)',range=[c[0]-radius,c[0]+radius]),
            yaxis=dict(title='Tracker Y 向左 (mm)',range=[c[1]-radius,c[1]+radius],tickmode='array',tickvals=(-ticks).tolist(),ticktext=[str(t) for t in ticks]),
            zaxis=dict(title='Tracker Z 向下 (mm)',range=[c[2]-radius,c[2]+radius],tickmode='array',tickvals=(-ticks).tolist(),ticktext=[str(t) for t in ticks]))
    def reset(ranges):
        updates={}
        for index,(center,radius) in enumerate(ranges):
            key='scene' if index==0 else 'scene2';settings=scene(center,radius)
            for axis in ['xaxis','yaxis','zaxis']:
                updates[f'{key}.{axis}.range']=settings[axis]['range']
            updates[f'{key}.camera']=camera
        return updates
    subtitle=binding.get('viewer_subtitle','旧 CAD 坐标桥接，待实物核对') if binding else '假设 pico_link ≡ Tracker FLU'
    scenes={'scene':scene(np.zeros(3),65)}
    if len(sides)>1:
        scenes['scene2']=scene(np.zeros(3),65)
    fig.update_layout(title=dict(text='TacCap master-v2026.10.22：Tracker / NOKOV 安装关系<br>'
        '<sup>'+subtitle+'；X 朝向你 / Y 向左 / Z 向下。橙色：Tracker；紫色：Marker 中心；实线轴：Tracker；虚线轴：NOKOV 刚体。</sup>'),
        **scenes,height=950,
        margin=dict(t=165,l=10,r=10,b=120),legend=dict(orientation='h',y=-.05),
        updatemenus=[dict(type='buttons',direction='left',x=.5,xanchor='center',y=1.12,buttons=[
            dict(label='夹爪整体',method='relayout',args=[reset(bounds)]),
            dict(label='Tracker 局部放大',method='relayout',args=[reset([(np.zeros(3),65)]*2)])])])
    fig.write_html(output/'urdf_tracker_nokov_preview.html',include_plotlyjs=True,full_html=True)
    if binding:
        fig.write_html(output/'urdf_tracker_nokov_cad_bridge.html',include_plotlyjs=True,full_html=True)
    fig.write_json(output/'viewer_figure.json')
    for p in [args.calibration_json,args.marker_template_json]:
        manifest['source_sha256'][str(p.resolve())]=hashlib.sha256(p.read_bytes()).hexdigest()
    if args.tracker_binding_json:
        manifest['source_sha256'][str(args.tracker_binding_json.resolve())]=hashlib.sha256(args.tracker_binding_json.read_bytes()).hexdigest()
        manifest['source_sha256'].update(binding.get('source_sha256',{}))
    write_json(output/'urdf_mapping.json',manifest)
    lines=['# Tracker / NOKOV 外参映射到主夹爪 URDF','',
        '模型：master-v2026.10.22；来源为用户确认的带 Tracker 版本。',
        (binding.get('description_zh','现已使用历史 CAD 桥接，移除 `pico_link = Tracker FLU` 的直接重合假设。桥接来自旧版原始 URDF 的 pico/TCP 链与程序保留的 Tracker→旧 TCP 参数；当前设备轴与历史 CAD 约定仍需实物复核。') if binding else '此预览假设 `pico_link` 与 Tracker FLU 重合，尚未独立测量。')+'标定状态仍为 needs_review。','',
        '标定给出 `X=T_B_T`；完整链为 `T_model_B = T_model_pico @ T_pico_tracker @ inverse(X)`。因此 Tracker→NOKOV 固定关节使用逆变换，模型几何保持其原有位置。','',
        f'新增链路：`<side>_pico_link → <side>_tracker_flu_link → <side>_nokov_tracker_rigid_link → Marker 中心`。Marker 中心来自命令指定的新模板；球直径 {args.marker_diameter_mm:g} mm。','',
        '[交互式实体模型与坐标系](urdf_tracker_nokov_preview.html)：可切换夹爪整体与 Tracker 局部；显示方向为 X 朝向观察者、Y 向左、Z 向下。','',
        '## 生成的 URDF','']
    for side,r in manifest['sides'].items():
        lines.extend([f'- {side}: `{r["derived_urdf"]}`',f'  - 固定关节 xyz（m）：{r["urdf_joint_xyz_m"]}',f'  - 固定关节 rpy（rad）：{r["urdf_joint_rpy_rad"]}'])
    lines.extend(['','原始两个 URDF、网格、关节、物性和碰撞均保留；派生文件增加质量为空的固定坐标链接和 Marker 示意球。',
        '已重新读取生成的 URDF，验证固定关节方向、单位、链式变换与原外参的一致性，并记录源文件 SHA256。详情见 [urdf_mapping.json](urdf_mapping.json)。','',
        '## 复现','', '```bash', 'cd '+str(project),
        'python3 tools/apply_pico_mount_to_urdf.py \\',
        '  --model-dir '+str(model)+' \\',
        '  --calibration-json '+str(args.calibration_json.resolve())+' \\',
        '  --marker-template-json '+str(args.marker_template_json.resolve())+' \\',
        *(['  --tracker-binding-json '+str(args.tracker_binding_json.resolve())+' \\'] if args.tracker_binding_json else []),
        '  --urdf-suffix '+args.urdf_suffix+' \\',
        *['  --side '+side+' \\' for side in sides],
        '  --marker-diameter-mm '+str(args.marker_diameter_mm)+' \\',
        '  --output-dir '+str(output),'```'])
    (output/'README_zh.md').write_text('\n'.join(lines)+'\n')
    print('Viewer:',output/'urdf_tracker_nokov_preview.html',flush=True)
    for side,r in manifest['sides'].items():
        print(side,'URDF:',r['derived_urdf'],flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-dir',type=Path,required=True)
    parser.add_argument('--calibration-json',type=Path,required=True)
    parser.add_argument('--marker-template-json',type=Path,required=True)
    parser.add_argument('--tracker-binding-json',type=Path)
    parser.add_argument('--urdf-suffix',default='_nokov_20261102')
    parser.add_argument('--side',choices=['left','right'],action='append')
    parser.add_argument('--marker-diameter-mm',type=float,default=6)
    parser.add_argument('--output-dir',type=Path,required=True)
    build(parser.parse_args())
