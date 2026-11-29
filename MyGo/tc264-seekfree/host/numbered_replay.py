"""Reproduce the numbered-route run using the local calibrated track lab."""
import argparse
import hashlib
import json
import math
import re
import subprocess
import sys
import tempfile
from statistics import median
from datetime import datetime
from pathlib import Path
from uuid import uuid4

PROJECT = Path(__file__).resolve().parents[1]
# Independent survey of arrow positions on the floor photo, in diagram order.
# The arrow on the shared eastbound strip is visited twice, on different passes.
GATES = [
    (260,36,'W'),(32,340,'S'),(312,465,'N'),(297,339,'N'),(487,250,'E'),
    (614,202,'N'),(365,158,'W'),(165,290,'S'),(441,336,'N'),(563,250,'E'),
    (614,288,'S'),(616,422,'S'),(700,505,'E'),(787,414,'N'),(850,325,'E'),
    (916,251,'N'),(1185,245,'S'),(1078,324,'W'),(986,410,'S'),(1105,505,'E'),
    (1334,412,'N'),(1334,179,'N'),(816,34,'W'),(549,38,'W')]
CORNERS = [(32,32),(34,502),(319,502),(285,254),(614,250),(614,147),
           (157,156),(173,428),(456,425),(428,249),(614,250),(618,505),
           (787,505),(785,325),(921,324),(911,180),(1190,177),(1178,328),
           (981,324),(992,506),(1333,505),(1332,32)]
TURNS = 'LLLRLLLLLRRLLRLRRRLLLL'
assert len(TURNS)==len(CORNERS)
def ground(x,y):
    return ((x-32)*.004,(y-32)*.004)
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def audit(run):
    frames=run['frames']
    seen=[]; i=0
    for n,(px,py,head) in enumerate(GATES,1):
        x,y=ground(px,py)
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
    for n,((px,py),direction) in enumerate(zip(CORNERS,TURNS),1):
        x,y=ground(px,py)
        # From the first physical approach through the first physical exit
        # of each gate, measure signed chassis rotation independently of firmware.
        inside=lambda f: math.hypot(f['x']-x,f['y']-y)<.16
        while i<len(frames) and not inside(frames[i]): i+=1
        if i==len(frames): break
        a=i
        while i<len(frames) and inside(frames[i]): i+=1
        if i==len(frames): break
        angle=math.degrees(frames[a]['h']-frames[i]['h'])
        ok=50<angle*(1 if direction=='L' else -1)<128
        turns.append(dict(turn=n,direction=direction,t=frames[i]['t'],yaw_deg=round(angle,1),passed=ok))
        if not ok: break
    last=frames[-1]
    parked=(last['phase']==5 and not last['fault'] and last['corners']==22 and
            abs(math.remainder(last['h']-math.pi,math.tau))<math.radians(15) and
            max(last['pl'],last['pr'],last['fan'])==0 and
            max(abs(last['l']),abs(last['r']))<.35 and run['summary']['distance_to_start_m']<.08)
    vertices=[ground(*p) for p in [(495,37),*CORNERS,(495,37)]]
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

def draw_track(lab,dest,run):
    from PIL import Image,ImageDraw,ImageFont
    image=Image.open(lab/'track.jpg').convert('RGB')
    pen=ImageDraw.Draw(image)
    vertices=[(495,37),*CORNERS,(495,37)]
    for a,b in zip(vertices,vertices[1:]):
        length=math.dist(a,b)
        for s in range(0,round(length),12):
            points=[tuple(v+(w-v)*min(1,t/length) for v,w in zip(a,b)) for t in (s,s+7)]
            pen.line(points,fill='#eb4861',width=3)
    pen.line([(32+f['x']/.004,32+f['y']/.004) for f in run['frames']],fill='#8dff74',width=2)
    font=ImageFont.truetype('arial.ttf',13) if sys.platform=='win32' else ImageFont.load_default()
    for n,(x,y,_) in enumerate(GATES,1):
        pen.ellipse((x-3,y-3,x+3,y+3),fill='#ffe589')
        pen.text((x+4,y-16),str(n),font=font,fill='white',stroke_width=2,stroke_fill='#202330')
    pen.ellipse((490,32,500,42),fill='#6ddfff',outline='#121c23')
    image.save(dest/'trajectory.png')

def driving_metrics(run):
    frames=run['frames']
    start=run['summary']['first_wheel_ms']
    if start is None: return {}
    start/=1000
    phases={name:0. for name in ('straight','approach','turn','return')}
    names={1:'straight',2:'approach',3:'turn',4:'return'}
    ay_max=0.
    corner_offset=0.
    vertices=[ground(*p) for p in [(495,37),*CORNERS,(495,37)]]
    for prev,f in zip(frames,frames[1:]):
        dt=f['t']-max(prev['t'],start)
        if dt<=0: continue
        if prev['phase'] in names: phases[names[prev['phase']]]+=dt
        speed=.5*(f['r']+f['l'])*math.pi*run['calibration']['diameter_m']
        ay_max=max(ay_max,abs(speed*math.radians(f['yaw'])))
        if f['phase']==3:
            i=f['corners']
            def offset(a,b):
                dx,dy=b[0]-a[0],b[1]-a[1]
                u=max(0,min(1,((f['x']-a[0])*dx+(f['y']-a[1])*dy)/(dx*dx+dy*dy)))
                return math.hypot(f['x']-a[0]-u*dx,f['y']-a[1]-u*dy)
            corner_offset=max(corner_offset,min(offset(vertices[i],vertices[i+1]),
                                                  offset(vertices[i+1],vertices[i+2])))
    return dict(driving_s=round(frames[-1]['t']-start,4),phase_s={k:round(v,4) for k,v in phases.items()},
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
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--lab',type=Path,required=True)
    p.add_argument('--scratch',type=Path,help='Run once, write an unpublished diagnostic to this directory')
    p.add_argument('--profile',choices=['balanced40','sprint40','probe50'],default='balanced40')
    p.add_argument('--lateral-limit',type=float,help='Optional plant body lateral acceleration cap in m/s²')
    p.add_argument('--voltage',type=float)
    p.add_argument('--yaw-response',type=float)
    args=p.parse_args()
    lab=args.lab.resolve()
    sys.path.insert(0,str(lab))
    import mygo
    from mygo_archive import save_trial,publish_batch
    from mygo_vision import compile_probe
    cfg=json.loads((lab/'ground-model.json').read_bytes())
    cfg.update(camera_period_ms=15,capture_age_ms=15,field_gap_ms=10)
    if args.lateral_limit is not None:cfg['lateral_accel_limit_mps2']=args.lateral_limit
    if args.voltage is not None:cfg['open_voltage']=args.voltage
    if args.yaw_response is not None:cfg['grip']=args.yaw_response
    stamp=datetime.now().astimezone()
    rev=subprocess.check_output(['git','rev-parse','HEAD'],cwd=PROJECT,text=True).strip()
    if not args.scratch and subprocess.check_output(['git','status','--porcelain','--','app','control','host/numbered_replay.py','host/plan_numbered_speed.py'],cwd=PROJECT).strip():
        raise RuntimeError('Commit the local route before publishing a revision-labelled replay')
    batch=lab/'output/mygo-runs'/(stamp.strftime('%Y%m%d-%H%M%S')+'-'+rev[:7]+'-numbered-'+uuid4().hex[:6])
    with tempfile.TemporaryDirectory() as tmp,tempfile.TemporaryDirectory(dir=lab/'output') as staging:
        tree,_,_,guard=mygo.sources(Path(tmp),rev,PROJECT)
        if args.profile!='balanced40':
            from plan_numbered_speed import generate,PROFILES
            params=PROFILES[args.profile]
            generate(*params[:6],tree/'control/numbered_speed.inc',params[6])
        exe=mygo.build(Path(tmp),tree,1,guard,True,numbered_course=True)
        stage=Path(staging)/'batch'
        dest=args.scratch or stage/'run-01'
        dest.mkdir(parents=True,exist_ok=True)
        label={'balanced40':'40 圈/秒 · 15 秒目标','sprint40':'40 圈/秒 · 冲刺对照','probe50':'50 圈/秒 · 10 秒探索'}[args.profile]
        if args.lateral_limit:label+=f' · 侧向上限 {args.lateral_limit:g} m/s²'
        if args.voltage: label+=f' · {args.voltage:g} V'
        if args.yaw_response: label+=f' · 偏航响应 {args.yaw_response:.0%}'
        scenario=dict(label=f'MyGo {rev[:7]} · 红线 1–24 · {label}',version=rev,enabled=1,
                      press_s3=True,limit_ms=100000,high_speed=True,clock_step_ms=1)
        case='mygo-numbered-50' if args.profile=='probe50' else 'mygo-numbered-40'
        run=mygo.simulate(exe,cfg,dest,case,scenario,None if args.scratch else compile_probe(Path(tmp),tree))
        result=audit(run)
        result.update(driving_metrics(run))
        result['ideal_fixed_path_floor_at_1g_s']=ideal_travel_floor(tree/'control/numbered_speed.inc',
                    50 if args.profile=='probe50' else 40,cfg['diameter_m'],cfg['effective_track_m'],9.81)
        times={g['marker']:g['t'] for g in result['gates']}
        markers=[dict(x=ground(x,y)[0],y=ground(x,y)[1],t=times.get(n)) for n,(x,y,_) in enumerate(GATES,1)]
        run['numbered_course']=dict(gates=result['gates'],markers=markers,turns=TURNS,
                                     vertices=[ground(x,y) for x,y in [(495,37),*CORNERS,(495,37)]])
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
            draw_track(lab,dest,run)
            assert len(run['vision']) and all((dest/(run['atlas']+f'-{i}.jpg')).is_file()
                       for i in {f['tile']//128 for f in run['frames'] if 'tile' in f})
            metadata=dict(batch_time=stamp.strftime('%Y-%m-%d %H:%M:%S'),ordinal=1,started_at=stamp.isoformat(),
                          speed_profile=args.profile,profile_sha256=sha(tree/'control/numbered_speed.inc'),
                          plant_sha256=sha(lab/'plant.py'),
                          host_executable_sha256=sha(exe),model_sha256=sha(lab/'ground-model.json'),
                          texture_sha256=sha(lab/'track.jpg'),clock_step_ms=1,
                          revision_time=int(subprocess.check_output(['git','show','-s','--format=%ct',rev],cwd=PROJECT)))
            entry=save_trial(dest,batch/dest.name,run,metadata)
            publish_batch(stage,batch,[entry])
            print(batch/'run-01/index.html')
        s=run['summary']
        print(f"passed={result['passed']} gates={len(result['gates'])} turns={len(result['turns'])}",
              {k:s[k] for k in ('fault','time_s','distance_m','distance_to_start_m','corners','peak_sampled_mean_wheel_rps')})
if __name__=='__main__':
    main()
