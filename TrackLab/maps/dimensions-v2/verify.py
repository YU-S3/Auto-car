"""Check the metric route, printed line and the two camera textures without driving."""
import base64
import hashlib
import io
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
LAB = HERE.parents[1]
sys.path.insert(0, str(LAB))
from course_map import load_course, with_course
from plant import FloorCamera


def main():
    course=load_course(HERE.name)
    cfg=with_course(dict(json.loads((LAB/'models/40rps-powered-fan.json').read_bytes()),map_id=HERE.name))
    camera=FloorCamera(cfg)
    script=(HERE/'floor-luma.js').read_text('ascii')
    uri=json.loads(script.partition('=')[2].rstrip(';'))
    browser=np.array(Image.open(io.BytesIO(base64.b64decode(uri.split(',',1)[1]))))
    assert np.array_equal(camera.floor,browser)
    x,y=course['x_cm'],course['y_cm']
    widths=[x['R']-x['L'],x['J']-x['G']]
    heights=[y['Z']-y['T'],y['rail']-y['box']]
    assert np.allclose(widths,[418.9,88]) and np.allclose(heights,[186.5,54])
    # Independent raster check of both straight orientations. Interpolate
    # threshold crossings to account for the finite pixel sampling.
    sx,sy=np.array(course['span_px'])/np.array([widths[0],heights[0]])
    ox,oy=course['origin_px']
    def paint_width(cx,cy,horizontal):
        col,row=round(ox+cx*sx),round(oy+cy*sy)
        trace=camera.floor[row-8:row+9,col] if horizontal else camera.floor[row,col-8:col+9]
        mask=trace>140
        assert mask[8] and not mask[0] and not mask[-1]
        idx=np.flatnonzero(np.diff(mask))
        assert len(idx)==2
        crossings=[i+(140.-float(trace[i]))/(float(trace[i+1])-float(trace[i])) for i in idx]
        return round((crossings[1]-crossings[0])/(sy if horizontal else sx),2)
    paint=[paint_width(40,y['T'],True),paint_width(30,y['Z'],True),
           paint_width(x['R'],y['bat1']+15,False),paint_width(x['L'],20,False),
           paint_width(x['G'],y['gcap1']+10,False),paint_width(x['G']+15,y['box'],True)]
    assert all(1.75<w<2.25 for w in paint),paint
    vertices=np.array(course['vertices_m'])
    assert np.array_equal(vertices[0],vertices[-1]) and len(vertices)==24
    assert len(course['markers'])==24
    ordered=[]
    for marker in course['markers']:
        leg=marker['segment']
        expected=vertices[leg]+marker['fraction']*(vertices[leg+1]-vertices[leg])
        assert np.allclose([marker['x'],marker['y']],expected,rtol=0,atol=3e-6)
        ordered.append((leg,marker['fraction']))
    assert sorted(ordered)==ordered
    # Sample ideal ground poses, independently of the closed-loop trajectory.
    # Near a symbol the center scanline may deliberately contain a gap or broad paint.
    clear=[]
    for a,b in zip(vertices,vertices[1:]):
        delta=b-a
        assert np.count_nonzero(delta)==1
        heading=math.atan2(delta[1],delta[0])
        passed=0
        for fraction in np.linspace(.05,.80,29):
            img=camera.capture((*(a+delta*fraction),heading))
            errors=[]
            center=cfg['camera_centre']
            for row in [85,95,105,115]:
                mask=img[row]>150
                if mask[center] and not mask[center-18] and not mask[center+18]:
                    left=np.flatnonzero(~mask[:center])[-1]
                    right=center+np.flatnonzero(~mask[center:])[0]
                    errors.append(abs((left+right)/2-center))
            passed+=len(errors)>=2 and max(errors,default=99)<=2.5
        clear.append(int(passed))
    assert all(clear)
    report=dict(map_id=course['id'],measurements=len(course['dimensions']),
                outer_perimeter_m=round(2*(widths[0]+heights[0])/100,6),
                numbered_polyline_m=round(np.linalg.norm(np.diff(vertices,axis=0),axis=1).sum(),6),
                corners=len(vertices)-2,markers=len(ordered),paint_width_samples_cm=paint,
                camera_poses_per_leg=29,leg_poses_with_centered_near_line=clear,
                camera_grayscale_identical=True,
                course_sha256=hashlib.sha256((HERE/'course.json').read_bytes()).hexdigest(),
                texture_sha256=hashlib.sha256((HERE/'floor.png').read_bytes()).hexdigest())
    (HERE/'verification.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')
    print(json.dumps(report))

if __name__=='__main__':
    main()
