"""Reproduce the numbered-route run using the local calibrated track lab."""
import argparse
import hashlib
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
from statistics import median
from datetime import datetime
from pathlib import Path
from uuid import uuid4

PROJECT = Path(__file__).resolve().parents[1]
TURNS = 'LLLRLLLLLRRLLRLRRRLLLL'

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def audit(run,vertices,gates):
    frames=run['frames']
    seen=[]; i=0
    for n,(x,y,head) in enumerate(gates,1):
        h=dict(E=0,S=math.pi/2,W=math.pi,N=-math.pi/2)[head]
        for j in range(max(1,i),len(frames)):
            prev,f=frames[j-1],frames[j]
            if abs(math.remainder(f['h']-h,math.tau))>math.radians(32): continue
            dx,dy=f['x']-x,f['y']-y
            longitudinal=dx*math.cos(h)+dy*math.sin(h)
            before=(prev['x']-x)*math.cos(h)+(prev['y']-y)*math.sin(h)
            if before<0<=longitudinal:
                u=-before/(longitudinal-before)
                cx=prev['x']+u*(f['x']-prev['x'])-x
                cy=prev['y']+u*(f['y']-prev['y'])-y
                lateral=-cx*math.sin(h)+cy*math.cos(h)
                if abs(lateral)>.075: continue
                seen.append(dict(marker=n,t=round(prev['t']+u*(f['t']-prev['t']),4),lateral_m=round(lateral,4),heading=head))
                i=j+1
                break
        else: break
    turns=[]; i=0
    turn_gate_radius_m = .16
    for n,((x,y),direction) in enumerate(zip(vertices[1:-1],TURNS),1):
        # Use the same physical gate for rotation, timing and sampled yaw rate.
        inside=lambda f: math.hypot(f['x']-x,f['y']-y)<turn_gate_radius_m
        while i<len(frames) and not inside(frames[i]): i+=1
        if i==len(frames): break
        a=i
        while i<len(frames) and inside(frames[i]): i+=1
        if i==len(frames): break
        angle=math.degrees(frames[a]['h']-frames[i]['h'])
        ok=50<angle*(1 if direction=='L' else -1)<128
        entry_s, exit_s = frames[a]['t'], frames[i]['t']
        peak_yaw = max((abs(f['yaw']) for f in frames[a:i] if 'yaw' in f), default=None)
        turns.append(dict(turn=n,direction=direction,t=exit_s,yaw_deg=round(angle,1),passed=ok,
                          gate_entry_s=entry_s,gate_duration_s=round(exit_s-entry_s,4),
                          gate_peak_abs_yaw_dps=round(peak_yaw,3) if peak_yaw is not None else None))
        if not ok: break
    last=frames[-1]
    parked=(last['phase']==5 and not last['fault'] and last['corners']==22 and
            abs(math.remainder(last['h']-math.pi,math.tau))<math.radians(15) and
            max(last['pl'],last['pr'],last['fan'])==0 and
            max(abs(last['l']),abs(last['r']))<.35 and run['summary']['distance_to_start_m']<.08)
    errors=[]
    for f in frames:
        idx=f['corners']
        ax,ay=vertices[idx]
        bx,by=vertices[idx+1]
        length=math.hypot(bx-ax,by-ay)
        ux,uy=(bx-ax)/length,(by-ay)/length
        dx,dy=f['x']-ax,f['y']-ay
        if .12<dx*ux+dy*uy<length-.12:
            errors.append(abs(dx*uy-dy*ux))
    errors.sort()
    during_turn=[(f['l']+f['r'])/2 for f in frames if f['phase']==3]
    return dict(gates=seen,turns=turns,parked_at_start=parked,
                straight_p95_error_m=errors[round(.95*(len(errors)-1))] if errors else None,
                straight_max_error_m=max(errors,default=None),
                turn_mean_wheel_rps_median=median(during_turn) if during_turn else None,
                passed=len(seen)==24 and len(turns)==22 and all(t['passed'] for t in turns) and parked)

def draw_track(lab,dest,run,course):
    from PIL import Image,ImageDraw,ImageFont
    image=Image.open(lab/course['texture']).convert('RGB')
    pen=ImageDraw.Draw(image)
    def pixel(x,y):
        ox,oy=course['origin_px']
        sx,sy=course['span_px']
        return ox+x*sx/course['span_x_m'],oy+y*sy/course['span_y_m']
    vertices=[pixel(*v) for v in course['vertices_m']]
    for a,b in zip(vertices,vertices[1:]):
        length=math.dist(a,b)
        for s in range(0,round(length),12):
            points=[tuple(v+(w-v)*min(1,t/length) for v,w in zip(a,b)) for t in (s,s+7)]
            pen.line(points,fill='#eb4861',width=3)
    pen.line([pixel(f['x'],f['y']) for f in run['frames']],fill='#8dff74',width=2)
    font=ImageFont.truetype('arial.ttf',13) if sys.platform=='win32' else ImageFont.load_default()
    for n,m in enumerate(course['markers'],1):
        x,y=pixel(m['x'],m['y'])
        pen.ellipse((x-3,y-3,x+3,y+3),fill='#ffe589')
        pen.text((x+4,y-16),str(n),font=font,fill='white',stroke_width=2,stroke_fill='#202330')
    x,y=vertices[0]
    pen.ellipse((x-5,y-5,x+5,y+5),fill='#6ddfff',outline='#121c23')
    image.save(dest/'trajectory.png')

def driving_metrics(run,vertices):
    frames=run['frames']
    start=run['summary']['first_wheel_ms']
    if start is None: return {}
    start/=1000
    phases={name:0. for name in ('straight','approach','turn','return')}
    names={1:'straight',2:'approach',3:'turn',4:'return'}
    ay_max=0.
    corner_offset=0.
    for prev,f in zip(frames,frames[1:]):
        dt=f['t']-max(prev['t'],start)
        if dt<=0: continue
        if prev['phase'] in names: phases[names[prev['phase']]]+=dt
        speed=f.get('ground_speed_mps',.5*(f['r']+f['l'])*math.pi*run['calibration']['diameter_m'])
        ay_max=max(ay_max,abs(speed*math.radians(f['yaw'])))
        if f['phase']==3:
            i=f['corners']
            def offset(a,b):
                dx,dy=b[0]-a[0],b[1]-a[1]
                u=max(0,min(1,((f['x']-a[0])*dx+(f['y']-a[1])*dy)/(dx*dx+dy*dy)))
                return math.hypot(f['x']-a[0]-u*dx,f['y']-a[1]-u*dy)
            corner_offset=max(corner_offset,min(offset(vertices[i],vertices[i+1]),
                                                  offset(vertices[i+1],vertices[i+2])))
    return dict(driving_s=round(run['summary']['time_s']-start,4),phase_s={k:round(v,4) for k,v in phases.items()},
                peak_lateral_mps2=round(ay_max,3),peak_bend_offset_m=round(corner_offset,4),
                min_voltage=min(f['volts'] for f in frames if f['t']>=start))

def ideal_travel_floor(profile, cruise_rps, diameter, track, lateral_limit):
    """Optimistic fixed-path bound, ignoring start, braking and motor lag.
    Use the smaller absolute curvature at the ends of each linear interval."""
    src=profile.read_text(encoding='ascii')
    max_wheel=int(re.search(r'NUMBERED_WHEEL_LIMIT_MRPS = (\d+)',src)[1])*.001
    knots=[tuple(map(int,line.strip(' {},\n').split(','))) for line in src.splitlines()
           if line.lstrip().startswith('{')]
    floor=0.
    for a,b in zip(knots,knots[1:]):
        k=min(abs(a[4]),abs(b[4]))*.001 if a[4]*b[4]>0 else 0.
        vmax=min(cruise_rps,max_wheel/(1+track*k*.5))*math.pi*diameter
        if k: vmax=min(vmax,math.sqrt(lateral_limit/k))
        floor+=(b[0]-a[0])*.001/vmax
    return round(floor,3)

def main():
    p=argparse.ArgumentParser(description=__doc__, epilog=(
        'Both output modes use external Track Lab to compile a temporary source tree from committed HEAD.'))
    p.add_argument('--lab',type=Path,required=True,help='Directory of the full external Track Lab')
    p.add_argument('--scratch',type=Path,help='Run once, write an unpublished diagnostic to this directory')
    p.add_argument('--profile',choices=['balanced40','sprint40','field-sprint40','probe50'],default='field-sprint40',
                   help='Select the 40/50 rps replay preset and the table generator profile when --table is omitted')
    p.add_argument('--table',type=Path,help='Use an existing numbered_speed.inc verbatim in the temporary build')
    p.add_argument('--lateral-limit',type=float,help='Optional plant body lateral acceleration cap in m/s²')
    p.add_argument('--camera-timing',choices=['sprint','field'],default='field',
                   help='Use calibrated ground-model timing or the historical 15 ms sprint comparison')
    p.add_argument('--voltage',type=float)
    p.add_argument('--yaw-response',type=float)
    p.add_argument('--imu-period-ms',type=float,default=9.6,
                   help='Simulated IMU sample interval in ms (104 Hz -> ~9.6 ms)')
    p.add_argument('--gyro-limit-dps',type=float,default=1000.0,
                   help='Simulated gyroscope saturation limit in deg/s')
    args=p.parse_args()
    if args.table is not None and not args.table.is_file():
        p.error(f'--table must name an existing file: {args.table}')
    lab=args.lab.resolve()
    sys.path.insert(0,str(lab))
    import mygo
    from mygo_archive import save_trial,publish_batch
    from mygo_vision import compile_probe
    from course_map import load_course,with_course
    cfg=with_course(json.loads((lab/'ground-model.json').read_bytes()))
    course=load_course(cfg['map_id'])
    vertices=course['vertices_m']
    gates=[(m['x'],m['y'],m['heading']) for m in course['markers']]
    assert len(vertices)==len(TURNS)+2 and len(gates)==24
    if args.camera_timing=='sprint':
        cfg.update(camera_period_ms=15,capture_age_ms=15,field_gap_ms=10)
    if args.lateral_limit is not None:cfg['lateral_accel_limit_mps2']=args.lateral_limit
    if args.voltage is not None:cfg['open_voltage']=args.voltage
    if args.yaw_response is not None:cfg['grip']=args.yaw_response
    cfg['imu_period_ms']=args.imu_period_ms
    cfg['gyro_limit_dps']=args.gyro_limit_dps
    stamp=datetime.now().astimezone()
    rev=subprocess.check_output(['git','rev-parse','HEAD'],cwd=PROJECT,text=True).strip()
    if not args.scratch and subprocess.check_output(['git','status','--porcelain','--','app','control','board'],cwd=PROJECT).strip():
        raise RuntimeError('Commit the local route before publishing a revision-labelled replay')
    batch=lab/'output/mygo-runs'/(stamp.strftime('%Y%m%d-%H%M%S')+'-'+rev[:7]+'-numbered-'+uuid4().hex[:6])
    with tempfile.TemporaryDirectory() as tmp,tempfile.TemporaryDirectory(dir=lab/'output') as staging:
        tree,_,_,guard=mygo.sources(Path(tmp),rev,PROJECT)
        table=tree/'control/numbered_speed.inc'
        if args.table is None:
            from plan_numbered_speed import generate,PROFILES
            params=PROFILES[args.profile]
            generate(*params[:6],table,params[6],vertices,cfg if args.profile=='field-sprint40' else None)
            planner_sha256=sha(Path(__file__).with_name('plan_numbered_speed.py'))
        else:
            shutil.copyfile(args.table,table)
            planner_sha256=None
        profile_sha256=sha(table)
        exe=mygo.build(Path(tmp),tree,1,guard,True,numbered_course=True)
        stage=Path(staging)/'batch'
        dest=args.scratch or stage/'run-01'
        dest.mkdir(parents=True,exist_ok=True)
        if args.table is None:
            label={'balanced40':'40 圈/秒 · 15 秒目标','sprint40':'40 圈/秒 · 冲刺对照',
                   'field-sprint40':'40 圈/秒 · d481535 冲刺实测适配','probe50':'50 圈/秒 · 10 秒探索'}[args.profile]
        else:
            label=f'{args.profile} · 固定速度表 {profile_sha256[:8]}'
        label+=f' · 相机 {cfg["camera_period_ms"]} ms / 帧龄 {cfg["capture_age_ms"]} ms'
        label+=f' · IMU {cfg["imu_period_ms"]:g} ms / ±{cfg["gyro_limit_dps"]:g}°/s'
        if args.lateral_limit:label+=f' · 侧向上限 {args.lateral_limit:g} m/s²'
        if args.voltage: label+=f' · {args.voltage:g} V'
        if cfg.get('physics_id'):label+=' · '+cfg['physics_id']
        if args.yaw_response: label+=f' · 偏航响应 {args.yaw_response:.0%}'
        scenario=dict(label=f'MyGo {rev[:7]} · {course["id"]} · 红线 1–24 · {label}',version=rev,enabled=1,
                      press_s3=True,limit_ms=100000,high_speed=True,clock_step_ms=1,trace_period_ms=5)
        provenance=dict(revision=rev,speed_profile=args.profile,camera_timing=args.camera_timing,
                        table_source='fixed' if args.table is not None else 'generated',
                        table_filename=args.table.name if args.table is not None else table.name,
                        profile_sha256=profile_sha256,planner_sha256=planner_sha256,
                        plant_sha256=sha(lab/'plant.py'),host_executable_sha256=sha(exe),
                        model_sha256=sha(lab/'ground-model.json'),map_id=course['id'],
                        course_sha256=sha(lab/'maps'/course['id']/'course.json'),
                        runner_sha256=sha(Path(__file__)),texture_sha256=sha(lab/course['texture']),
                        clock_step_ms=scenario['clock_step_ms'],trace_period_ms=scenario['trace_period_ms'],
                        imu_period_ms=cfg['imu_period_ms'],gyro_limit_dps=cfg['gyro_limit_dps'])
        case='mygo-numbered-50' if args.profile=='probe50' else 'mygo-numbered-40'
        run=mygo.simulate(exe,cfg,dest,case,scenario,None if args.scratch else compile_probe(Path(tmp),tree))
        result=audit(run,vertices,gates)
        result.update(driving_metrics(run,vertices))
        result['ideal_fixed_path_floor_at_1g_s']=ideal_travel_floor(table,
                    50 if args.profile=='probe50' else 40,cfg['diameter_m'],cfg['effective_track_m'],9.81)
        result['provenance']=provenance
        run['provenance']=provenance
        times={g['marker']:g['t'] for g in result['gates']}
        markers=[dict(x=x,y=y,t=times.get(n)) for n,(x,y,_) in enumerate(gates,1)]
        run['numbered_course']=dict(gates=result['gates'],markers=markers,turns=TURNS,
                                     vertices=vertices)
        run['summary']['lap']=result['passed']
        if result['passed']:
            run['outcome']=run['summary']['result']='24 个路标按序通过，22 个弯后返回起点停车'
        for e in run['summary']['phases']:
            if e['phase']=='左转' and e['corners']<len(TURNS):
                e['phase']='左转' if TURNS[e['corners']]=='L' else '右转'
        (dest/'audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
        if args.scratch:
            (dest/'debug.json').write_text(json.dumps(run,ensure_ascii=False),encoding='utf8')
        else:
            draw_track(lab,dest,run,course)
            assert len(run['vision']) and all((dest/(run['atlas']+f'-{i}.jpg')).is_file()
                       for i in {f['tile']//128 for f in run['frames'] if 'tile' in f})
            metadata=dict(batch_time=stamp.strftime('%Y-%m-%d %H:%M:%S'),ordinal=1,started_at=stamp.isoformat(),
                          revision_time=int(subprocess.check_output(['git','show','-s','--format=%ct',rev],cwd=PROJECT)),
                          **provenance)
            entry=save_trial(dest,batch/dest.name,run,metadata)
            publish_batch(stage,batch,[entry])
            print(batch/'run-01/index.html')
        s=run['summary']
        print(f"passed={result['passed']} gates={len(result['gates'])} turns={len(result['turns'])}",
              {k:s[k] for k in ('fault','time_s','distance_m','distance_to_start_m','corners','peak_sampled_mean_wheel_rps')})
if __name__=='__main__':
    main()
