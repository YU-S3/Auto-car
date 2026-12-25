"""Re-run the original controller and isolate the left lamp in its captured views."""
import csv
import ctypes as ct
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent
BATCH = OUT.parent
LAB = next(p for p in OUT.parents if (p/'plant.py').is_file())
sys.path.insert(0, str(LAB))
import mygo, plant
from course_map import load_course, with_course

COURSE = load_course()
VERTICES = np.array(COURSE['vertices_m'])


class StraightLamp(plant.FloorCamera):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.floor = self.floor.copy()
        # Copy a clean section of this same vertical white line over the lamp only.
        m = COURSE['y_cm']
        y0, y1 = m['llamp0']/100-.01, m['llamp1']/100+.01
        u = np.rint(self.origin[0]+np.array([-.087,.087])*self.span[0]/cfg['span_x_m']).astype(int)
        v = np.rint(self.origin[1]+np.array([y0-.03,y0,y1])*self.span[1]/cfg['span_y_m']).astype(int)
        self.floor[v[1]:v[2]+1,u[0]:u[1]+1] = self.floor[v[0],u[0]:u[1]+1]


def detector(tree, tmp):
    file = tmp/'junction_probe.c'
    file.write_text("""
#include "vision.h"
extern int reject_stage, candidate_row, ignore_diode;
__declspec(dllexport) void inspect(const Pixel *im,int far,int skip,int *out){
    ignore_diode=skip;
    int thr[3], g=vision_frame_thresholds(im,thr);
    RouteView v=vision_route_thresholds(im,far,thr,g,0);
    JunctionView j=vision_junction_thresholds(im,&v,thr,PHOTO_PREVIEW_ROW,0);
    out[0]=j.ports; out[1]=j.cx; out[2]=j.cy; out[3]=j.confidence;
    out[4]=reject_stage; out[5]=candidate_row; out[6]=v.diode_y;
}
""".replace('#include "vision.h"','#include "vision.h"\n#include "course_dynamics.h"'),encoding='utf8')
    c = tree/'control'
    # Observe the exact return branch, preserving each condition and return value.
    source=(c/'vision.c').read_text(encoding='utf8')
    a=source.index('JunctionView vision_junction_thresholds(')
    b=source.index('return jv;', source.index('jv.detected=1;',a))
    part=source[a:b]
    part=part.replace('JunctionView jv={','reject_stage=0; candidate_row=-1; JunctionView jv={')
    assert part.count('return jv;') == 5
    for stage in range(1,6):
        part=part.replace('return jv;', '{reject_stage=%d; return (jv);}' % stage,1)
    part=part.replace('if(cand_y<0){reject_stage=3;', 'candidate_row=cand_y; if(cand_y<0){reject_stage=3;')
    part=part.replace('if(v->diode_y>=0 &&', 'if(!ignore_diode && v->diode_y>=0 &&')
    instrumented=tmp/'observed_vision.c'
    instrumented.write_text('int reject_stage,candidate_row,ignore_diode;\n'+source[:a]+part+source[b:],encoding='utf8')
    target = tmp/'probe.dll'
    subprocess.run(['gcc','-shared','-O2','-DMYGO_HIGH_SPEED_MODE=1','-I',c,file,instrumented,c/'vision_features.c','-o',target,'-lm'],check=True)
    dll = ct.CDLL(str(target))
    def read(im, far=0, skip=0):
        result = (ct.c_int*7)()
        dll.inspect(ct.c_void_p(im.ctypes.data),ct.c_int(far),ct.c_int(skip),result)
        return list(result)
    return dll,read


def read_events(path):
    with path.open(encoding='utf8') as f:
        return [{k:int(v) for k,v in row.items()} for row in csv.DictReader(f)]


def main():
    # Windows keeps loaded DLLs locked until the handle is released.
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        tmp = Path(tmp)
        base = json.loads((BATCH/'run-01/telemetry.json').read_bytes())
        tree,_,_,guard = mygo.sources(tmp,base['version'],None)
        dll,read = detector(tree,tmp)
        exe = mygo.build(tmp,tree,1,guard,high_speed=True,numbered_course=True,photo_route=True,
                         continuous=True,match_legacy_imu=True)
        selected = {1:[283,287,288], 2:[279,283,284], 3:[283,287,288], 4:[282,285,287],
                    5:list(range(493,524))+[525,540]}
        pictures = {}
        result = {}
        for s, ids in selected.items():
            path=BATCH/f'run-{s:02d}'
            tel=json.loads((path/'telemetry.json').read_bytes())
            frames={f['frame']:f for f in tel['frames'] if 'capture_pose' in f}
            cam=plant.FloorCamera(tel['calibration'])
            clean=StraightLamp(tel['calibration'])
            ev=read_events(path/'photo-events.csv')
            diagnostics=[]
            for seq in ids:
                pose=frames[seq]['capture_pose']
                im=cam.capture(pose)
                blank=clean.capture(pose)
                row=next(r for r in ev if r['frame']==seq)
                orig=read(im)
                counter=read(blank)
                diagnostics.append(dict(frame=seq,archive_ports=row['ports'],archive_row=row['row'],
                                        at_pose_m=pose[:2],original_probe=orig,lamp_as_line=counter,
                                        diode_veto_bypassed=read(im,skip=1),
                                        pixels_changed=int((im!=blank).sum()),phase=row['photo_phase']))
                pictures[s,seq]=(im,blank,orig,counter)
            cfg=with_course(json.loads((LAB/'output/fan-heading-20261201/40rps-powered-fan.json').read_bytes()))
            cfg.update(camera_period_ms=20,capture_age_ms=15,field_gap_ms=20)
            scenario=dict(label='left-lamp-ablation',version=tel['version'],enabled=1,press_s3=True,limit_ms=120000,
                          high_speed=True,clock_step_ms=1,trace_period_ms=5,continuous=True,latest_field=True,
                          field_seed=s,field_inputs='both',sensor_profile='field-glare',straight_disturbance='matched')
            stage=tmp/f'run-{s}';stage.mkdir()
            with patch.object(plant,'FloorCamera',StraightLamp):
                trial=mygo.simulate(exe,cfg,stage,'mygo-photo-40',scenario)
            turns=[]
            for r in read_events(stage/'photo-events.csv'):
                if r['photo_phase']==2 and r['step'] not in [a['step'] for a in turns]:
                    f=min(trial['frames'],key=lambda f:abs(f['t']-r['ms']*.001))
                    turns.append(dict(step=r['step'],ms=r['ms'],x=f['x'],y=f['y']))
            result[s]=dict(fixed_frames=diagnostics, ablation_turns=turns,ablation_fault=trial['summary']['fault'])
        (OUT/'evidence.json').write_text(json.dumps(result,indent=2),encoding='utf8')
        draw(pictures)


def draw(pictures):
    fontpath='C:/Windows/Fonts/msyh.ttc'
    font=ImageFont.truetype(fontpath,21)
    small=ImageFont.truetype(fontpath,16)
    chosen=[(1,283),(1,288),(4,287),(5,510)]
    page=Image.new('RGB',(884,378),'#f4f3ef')
    pen=ImageDraw.Draw(page)
    for i,(key,title) in enumerate(zip(chosen,['第1趟 · 先看到真弯','第1趟 · 停车前','第4趟 · 开始左转','第5趟 · 应左转处'])):
        im,blank,orig,counter=pictures[key]
        x=12+218*i
        pen.text((x,5),title,font=font,fill='#18252f')
        tile=Image.fromarray(im).convert('RGB').resize((192,240),Image.Resampling.NEAREST)
        if orig[0]:
            cx,cy=orig[1]*2,orig[2]*2
            ImageDraw.Draw(tile).ellipse((cx-8,cy-8,cx+8,cy+8),outline='#ff842e',width=3)
        page.paste(tile,(x,42))
        pen.text((x,287),f'第 {key[1]} 帧',font=small,fill='#24333a')
        change={0:'无路口',3:'来路＋左',7:'来路＋左＋前',9:'来路＋右',11:'来路＋左＋右'}
        pen.text((x,314),'原图：'+change.get(orig[0],str(orig[0])),font=small,fill='#24333a')
        pen.text((x,340),'去灯泡：'+change.get(counter[0],str(counter[0])),font=small,fill='#24333a')
    page.save(OUT/'junctions.png')


if __name__=='__main__':
    main()
