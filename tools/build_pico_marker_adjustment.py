#!/usr/bin/env python3
"""Build an offline CAD alignment editor from a calibrated URDF mapping."""
import argparse
import base64
import copy
import html
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from plotly.offline import get_plotlyjs


def build(root):
    root = root.resolve()
    mapping = json.loads((root/'urdf_mapping.json').read_text())
    binding = json.loads((root/'tracker_cad_binding_initial.json').read_text())
    result = json.loads(Path(mapping['source_calibration']).read_text())
    source = json.loads((root/'viewer_figure.json').read_text())
    side = mapping['sides']['right']
    scene_key = side['viewer_scene']
    traces = []
    for trace in source['data']:
        if trace.get('scene', 'scene') == scene_key:
            trace = copy.deepcopy(trace)
            trace['scene'] = 'scene'
            trace['showlegend'] = True
            traces.append(trace)
    scene = copy.deepcopy(source['layout'][scene_key])
    scene.pop('domain', None)
    scene['camera']['eye'] = dict(x=1.65, y=0, z=0)
    scene['xaxis']['range'] = [-75, 55]
    figure = dict(data=traces, layout=dict(scene=scene,
        margin=dict(t=15, l=0, r=0, b=65),
        legend=dict(orientation='h', y=-.02, font=dict(size=10)),
        paper_bgcolor='white', uirevision='keep-view'))
    c = np.array(binding['pairs']['right']['T_pico_tracker']['matrix'])
    x = np.array(result['pairs']['right']['T_Bs_Ts']['matrix'])
    b = c@np.linalg.inv(x)
    markers = side['marker_centres_body_mm']
    # XY diagram shows metric marker centres in the canonical NOKOV frame.
    points = np.array(list(markers.values()))
    lo, hi = points[:, :2].min(0)-8, points[:, :2].max(0)+8
    size = hi-lo
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{lo[0]} {-hi[1]} {size[0]} {size[1]}">',
           '<rect x="-200" y="-200" width="400" height="400" fill="#f4f1fa"/>',
           '<g font-family="sans-serif" font-size="4.5" fill="#6638a4">']
    for key, p in markers.items():
        svg.extend([f'<circle cx="{p[0]}" cy="{-p[1]}" r="2" fill="#a64bcd"/>',
                    f'<text x="{p[0]+2.4}" y="{-p[1]-2.3}">M{html.escape(key)}</text>'])
    svg.append('</g></svg>')
    diagram = ''.join(svg)
    (root/'reference_layout.svg').write_text(diagram)
    urdf_path = Path(side['derived_urdf'])
    robot = ET.parse(urdf_path).getroot()
    for mesh in robot.findall('.//mesh'):
        mesh.set('filename', (urdf_path.parent/mesh.get('filename')).resolve().as_uri())
    payload = dict(figure=figure, binding=binding, C=c.tolist(), X=x.tolist(), B=b.tolist(),
        markers=markers, marker_diameter_mm=mapping['marker_diameter_mm'],
        urdf=ET.tostring(robot, encoding='unicode'), calibration_path=mapping['source_calibration'],
        sessions=[Path(s).name for s in result['sessions']],
        calibration_body_frame=result.get('canonical_body_frame', 'NOKOV body frame'))
    template = Path(__file__).with_name('pico_marker_adjustment.html').read_text()
    template = template.replace('__DIAGRAM__', base64.b64encode(diagram.encode()).decode())
    template = template.replace('__PLOTLY__', get_plotlyjs())
    template = template.replace('__DATA__', json.dumps(payload, ensure_ascii=False).replace('</', '<\\/'))
    path = root/'right_tracker_adjustment.html'
    path.write_text(template)
    print(path)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mapping-dir', type=Path, required=True)
    build(parser.parse_args().mapping_dir)
