"""Replay the numbered or photo route in Track Lab, or audit saved telemetry offline."""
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
HEADINGS = dict(E=0, S=math.pi / 2, W=math.pi, N=-math.pi / 2)
TURN_GATE_RADIUS_M = 0.16
PHOTO_BUILD_MARKER = b'MYGO_REPLAY_ROUTE_PLAN_MODE=1'
FIRMWARE_DIRS = ('app', 'board', 'control', 'user')
FIRMWARE_SUFFIXES = frozenset(('.c', '.h', '.inc'))

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def audit(run,vertices,gates,turn_directions=TURNS):
    frames=run['frames']
    seen=[]; i=0
    for n,(x,y,head) in enumerate(gates,1):
        h=HEADINGS[head]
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
    for n,((x,y),direction) in enumerate(zip(vertices[1:-1],turn_directions),1):
        # Use the same physical gate for rotation, timing and sampled yaw rate.
        inside=lambda f: math.hypot(f['x']-x,f['y']-y)<TURN_GATE_RADIUS_M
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

def archived_geometry(run):
    geometry = run['numbered_course']
    vertices = geometry['vertices']
    markers = geometry['markers']
    saved_headings = {gate['marker']: gate['heading'] for gate in geometry.get('gates', [])}
    headings = [marker.get('heading', saved_headings.get(i)) for i, marker in enumerate(markers, 1)]
    if any(heading is None for heading in headings):
        headings = infer_marker_headings(vertices, markers, headings)
    return vertices, [(marker['x'], marker['y'], heading) for marker, heading in zip(markers, headings)], geometry.get('turns', TURNS)


def infer_marker_headings(vertices, markers, headings):
    # Legacy traces omit headings for unseen gates. Project onto the ordered
    # segments, minimizing errors over the whole route to resolve crossings.
    segments = []
    base_s = 0.0
    for (ax, ay), (bx, by) in zip(vertices, vertices[1:]):
        length = math.hypot(bx-ax, by-ay)
        ux, uy = (bx-ax)/length, (by-ay)/length
        angle = math.atan2(uy, ux)
        direction = min(HEADINGS, key=lambda h: abs(math.remainder(angle-HEADINGS[h], math.tau)))
        segments.append((ax, ay, ux, uy, length, base_s, direction))
        base_s += length
    paths = [(0., 0., ())]
    for marker, heading in zip(markers, headings):
        next_paths = []
        for ax, ay, ux, uy, length, base_s, direction in segments:
            dx, dy = marker['x']-ax, marker['y']-ay
            along = min(length, max(0., dx*ux + dy*uy))
            station = base_s + along
            previous = min((path for path in paths if path[1] <= station+.001), default=None)
            if previous is not None:
                cost, _, previous_headings = previous
                cost += (dx-along*ux)**2 + (dy-along*uy)**2
                if heading is not None and heading != direction:
                    cost += .25**2
                next_paths.append((cost, station, previous_headings+(heading or direction,)))
        paths = next_paths
    return min(paths)[2]


def first_bend_metrics(run, vertices, direction, scored_turn):
    frames = run['frames']
    start, bend, end = vertices[:3]
    entry_length = math.dist(start, bend)
    ux, uy = ((bend[i]-start[i])/entry_length for i in range(2))
    exit_length = math.dist(bend, end)
    ex, ey = ((end[i]-bend[i])/exit_length for i in range(2))
    exit_heading = math.atan2(ey, ex)
    pivot_index = next((i for i, f in enumerate(frames) if f.get('phase') == 3), None)
    pivot = frames[pivot_index] if pivot_index is not None else None
    pivot_end = (next((i for i in range(pivot_index+1, len(frames)) if frames[i].get('phase') != 3),
                      len(frames)) if pivot is not None else None)
    gate_start = next((i for i, f in enumerate(frames)
                       if math.hypot(f['x']-bend[0], f['y']-bend[1]) < TURN_GATE_RADIUS_M), None)
    gate_end = (next((i for i in range(gate_start+1, len(frames))
                      if math.hypot(frames[i]['x']-bend[0], frames[i]['y']-bend[1]) >= TURN_GATE_RADIUS_M),
                     None) if gate_start is not None else None)
    gate_exit = frames[gate_end] if gate_end is not None else None
    exit_cross_m = None
    exit_cross_s = None
    if gate_start is not None:
        # The outgoing tangent station is reached only in the forward direction,
        # with the chassis aligned to the outgoing leg and inside the marker-width band.
        previous = None
        through_gate = frames[gate_start:gate_end+1 if gate_end is not None else None]
        for frame in through_gate:
            dx, dy = frame['x']-bend[0], frame['y']-bend[1]
            along, lateral = dx*ex + dy*ey, -dx*ey + dy*ex
            aligned = abs(math.remainder(frame['h']-exit_heading, math.tau)) <= math.radians(32)
            if previous is not None and previous[0] < .1 <= along and aligned:
                before, prev_lateral, prev_t = previous
                fraction = (.1-before)/(along-before)
                offset = prev_lateral + fraction*(lateral-prev_lateral)
                if abs(offset) <= .075:
                    exit_cross_m = offset
                    exit_cross_s = prev_t + fraction*(frame['t']-prev_t)
                    break
            previous = (along, lateral, frame['t'])
    pivot_frames = frames[pivot_index:pivot_end] if pivot is not None else []
    have_limit_samples = pivot_frames and all(isinstance(f.get('outer_wheel_saturated'), (bool, int))
                                               for f in pivot_frames)
    trusted_exit_ms = next((f['photo_first_trusted_exit_ms'] for f in frames[pivot_index or 0:]
                            if f.get('photo_first_trusted_exit_ms')), None)
    return dict(direction=direction,
                pivot_command_s=pivot['t'] if pivot is not None else None,
                entry_longitudinal_distance_m=(round((bend[0]-pivot['x'])*ux + (bend[1]-pivot['y'])*uy, 4)
                                               if pivot is not None else None),
                pivot_command_end_s=frames[pivot_end]['t'] if pivot is not None and pivot_end < len(frames) else None,
                track_turn_gate_entry_s=frames[gate_start]['t'] if gate_start is not None else None,
                track_turn_gate_exit_s=gate_exit['t'] if gate_exit is not None else None,
                track_turn_gate_duration_s=scored_turn['gate_duration_s'] if scored_turn else None,
                track_turn_gate_yaw_deg=scored_turn['yaw_deg'] if scored_turn else None,
                track_turn_gate_passed=bool(scored_turn and scored_turn['passed']),
                exit_tangent_crossing_s=round(exit_cross_s, 4) if exit_cross_s is not None else None,
                exit_tangent_lateral_error_m=round(exit_cross_m, 4) if exit_cross_m is not None else None,
                first_trusted_exit_s=trusted_exit_ms/1000 if trusted_exit_ms is not None else None,
                outer_wheel_saturation_fraction=(sum(bool(f['outer_wheel_saturated']) for f in pivot_frames)/len(pivot_frames)
                                                 if have_limit_samples else None))


def score(run, vertices, gates, turns=TURNS):
    result = audit(run, vertices, gates, turns)
    result.update(driving_metrics(run, vertices))
    result['first_bend'] = first_bend_metrics(run, vertices, turns[0], next(iter(result['turns']), None))
    return result


def json_sha(data):
    return hashlib.sha256(json.dumps(data, ensure_ascii=False, sort_keys=True,
                                    separators=(',', ':')).encode('utf8')).hexdigest()


def select_photo_build(tree):
    # The existing Track Lab build keyword enables the numbered source set.
    # Route selection in these revisions is local to the app translation unit.
    app = tree/'app/vehicle_app.c'
    source = app.read_bytes()
    mode = re.compile(rb'(?m)^#ifndef MYGO_ROUTE_PLAN_MODE\r?\n#define MYGO_ROUTE_PLAN_MODE 0\r?\n#endif')
    replacement = (b'#if defined(MYGO_ROUTE_PLAN_MODE) && MYGO_ROUTE_PLAN_MODE != 1\n'
                   b'#error Track Lab supplied a conflicting MYGO_ROUTE_PLAN_MODE\n'
                   b'#endif\n#ifndef MYGO_ROUTE_PLAN_MODE\n#define MYGO_ROUTE_PLAN_MODE 1\n#endif\n'
                   b'static const volatile char replay_route_mode[] = "' + PHOTO_BUILD_MARKER + b'";')
    source, mode_count = mode.subn(replacement, source)
    start = re.compile(rb'(?m)^void vehicle_app_run\(void\)\r?\n\{')
    source, start_count = start.subn(lambda match: match[0] + b'\n    (void)replay_route_mode[0];', source)
    if mode_count != 1 or start_count != 1:
        raise RuntimeError('This revision uses a different route build layout. Update the Track Lab route adapter.')
    app.write_bytes(source)
    return sha(app)


def overlay_working_sources(tree):
    tracked_and_new = subprocess.check_output(
        ['git', 'ls-files', '-z', '--cached', '--others', '--exclude-standard', '--', *FIRMWARE_DIRS],
        cwd=PROJECT, timeout=15).decode('utf8').split('\0')
    dirty = subprocess.check_output(['git', 'status', '--porcelain', '--', *FIRMWARE_DIRS],
                                    cwd=PROJECT, timeout=15).decode('utf8').splitlines()
    for relative in sorted({Path(name) for name in tracked_and_new if Path(name).suffix in FIRMWARE_SUFFIXES}):
        source, target = PROJECT/relative, tree/relative
        if source.is_file():
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, target)
        else:
            target.unlink(missing_ok=True)
    return dirty


def firmware_source_hash(tree):
    return json_sha({path.relative_to(tree).as_posix(): sha(path)
                     for directory in FIRMWARE_DIRS for path in (tree/directory).rglob('*')
                     if path.is_file() and path.suffix in FIRMWARE_SUFFIXES})


def main():
    p=argparse.ArgumentParser(description=__doc__, epilog=(
        'Live replay uses the full external Track Lab to compile a temporary source tree from a committed revision.'))
    p.add_argument('--lab',type=Path,help='Directory of the full external Track Lab')
    p.add_argument('--audit-telemetry',type=Path,help='Score a saved telemetry.json or debug.json without Track Lab')
    p.add_argument('--audit-output',type=Path,help='Write the offline score here (default: stdout)')
    p.add_argument('--revision',default='HEAD',help='Committed firmware revision to replay (default: HEAD)')
    p.add_argument('--working-tree',action='store_true',
                   help='Overlay current firmware sources on HEAD for an unpublished --scratch run')
    p.add_argument('--route-mode',choices=['numbered','photo'],default='numbered',
                   help='Firmware route mode for live replay (default: numbered)')
    p.add_argument('--map-id',help='Override the Track Lab model map (photo baseline: dimensions-v2)')
    p.add_argument('--expect-model-sha256',help='Require this SHA-256 for the input ground-model.json')
    p.add_argument('--expect-executable-sha256',help='Require this SHA-256 for the built host executable')
    p.add_argument('--scratch',type=Path,help='Run once, write an unpublished diagnostic to this directory')
    p.add_argument('--profile',choices=['balanced40','sprint40','field-sprint40','probe50'],default='field-sprint40',
                   help='Select the 40/50 rps replay preset and the table generator profile when --table is omitted')
    p.add_argument('--table',type=Path,help='Use an existing numbered_speed.inc verbatim in the temporary build')
    p.add_argument('--lateral-limit',type=float,help='Optional plant body lateral acceleration cap in m/s²')
    p.add_argument('--camera-timing',choices=['sprint','field'],default='field',
                   help='Use calibrated ground-model timing or the historical 15 ms sprint comparison')
    p.add_argument('--camera-period-ms',type=int,help='Override the interval between delivered camera pairs')
    p.add_argument('--capture-age-ms',type=int,help='Override the older field age at pair delivery')
    p.add_argument('--field-gap-ms',type=int,help='Override the interval between the two fields of each pair')
    p.add_argument('--camera-phase-ms',type=int,help='Shift pair delivery by 0 to period−1 ms (requires Track Lab support)')
    p.add_argument('--voltage',type=float)
    p.add_argument('--yaw-response',type=float)
    p.add_argument('--imu-period-ms',type=float,default=9.6,
                   help='Simulated IMU sample interval in ms (104 Hz -> ~9.6 ms)')
    p.add_argument('--gyro-limit-dps',type=float,default=1000.0,
                   help='Simulated gyroscope saturation limit in deg/s')
    args=p.parse_args()
    if args.audit_telemetry is not None:
        if args.lab is not None:
            p.error('--audit-telemetry scores existing telemetry without --lab')
        run = json.loads(args.audit_telemetry.read_bytes())
        result = score(run, *archived_geometry(run))
        result['telemetry_sha256'] = sha(args.audit_telemetry)
        result['provenance'] = run.get('provenance', run.get('trial', {}))
        output = json.dumps(result,ensure_ascii=False,indent=2)+'\n'
        if args.audit_output is None:
            print(output, end='')
        else:
            args.audit_output.write_text(output, encoding='utf8')
        return
    if args.working_tree and (args.scratch is None or args.revision != 'HEAD'):
        p.error('--working-tree requires --scratch and the default HEAD revision')
    if args.lab is None or args.audit_output is not None:
        p.error('Live replay requires --lab. --audit-output applies only to --audit-telemetry.')
    if args.table is not None and not args.table.is_file():
        p.error(f'--table must name an existing file: {args.table}')
    photo = args.route_mode == 'photo'
    if photo and (args.table is not None or args.profile == 'probe50'):
        p.error('Photo replay uses the firmware 40 rps setting and accepts no numbered speed table')
    lab=args.lab.resolve()
    required = ('mygo.py', 'plant.py', 'mygo_archive.py', 'mygo_vision.py', 'course_map.py', 'ground-model.json')
    missing = [name for name in required if not (lab/name).is_file()]
    if missing:
        p.error(f'Full external Track Lab required at {lab}. Missing: {", ".join(missing)}')
    sys.path.insert(0,str(lab))
    import mygo
    from mygo_archive import save_trial,publish_batch
    from mygo_vision import compile_probe
    from course_map import load_course,with_course
    model = lab/'ground-model.json'
    model_sha = sha(model)
    if args.expect_model_sha256 is not None and model_sha != args.expect_model_sha256.lower():
        p.error(f'Ground model SHA-256 mismatch. Got {model_sha} from {model}')
    model_config = json.loads(model.read_bytes())
    if args.map_id is not None:
        model_config['map_id'] = args.map_id
    elif photo:
        model_config['map_id'] = 'dimensions-v2'
    cfg=with_course(model_config)
    course=load_course(cfg['map_id'])
    vertices=course['vertices_m']
    gates=[(m['x'],m['y'],m['heading']) for m in course['markers']]
    turns = ''.join('R' if (b[0]-a[0])*(c[1]-b[1]) > (b[1]-a[1])*(c[0]-b[0]) else 'L'
                    for a,b,c in zip(vertices,vertices[1:],vertices[2:]))
    if not photo:
        turns = TURNS
    if len(vertices) != len(TURNS)+2 or len(gates) != 24:
        p.error('The full-course scorer requires a 24-marker route with 22 bends')
    if args.camera_timing=='sprint':
        cfg.update(camera_period_ms=15,capture_age_ms=15,field_gap_ms=10)
    timing = ('camera_period_ms','capture_age_ms','field_gap_ms','camera_phase_ms')
    overrides = {key: getattr(args, key) for key in timing if getattr(args, key) is not None}
    cfg.update(overrides)
    if cfg['camera_period_ms'] <= 0 or not 0 <= cfg['field_gap_ms'] <= cfg['capture_age_ms']:
        p.error('Camera period must be positive and capture age must be at least the nonnegative field gap')
    if not 0 <= cfg.get('camera_phase_ms', 0) < cfg['camera_period_ms']:
        p.error('Camera phase must be nonnegative and smaller than the delivery period')
    if args.lateral_limit is not None:cfg['lateral_accel_limit_mps2']=args.lateral_limit
    if args.voltage is not None:cfg['open_voltage']=args.voltage
    if args.yaw_response is not None:cfg['grip']=args.yaw_response
    cfg['imu_period_ms']=args.imu_period_ms
    cfg['gyro_limit_dps']=args.gyro_limit_dps
    stamp=datetime.now().astimezone()
    revision = subprocess.run(['git','rev-parse','--verify','--end-of-options',f'{args.revision}^{{commit}}'],
                              cwd=PROJECT,text=True,capture_output=True,timeout=15)
    if revision.returncode:
        p.error(f'Invalid firmware revision {args.revision!r}')
    rev = revision.stdout.strip()
    if args.revision == 'HEAD' and not args.scratch and subprocess.check_output(
            ['git','status','--porcelain','--','app','control','board'],cwd=PROJECT,timeout=15).strip():
        raise RuntimeError('Commit the local route before publishing a revision-labelled replay')
    batch=lab/'output/mygo-runs'/(stamp.strftime('%Y%m%d-%H%M%S')+'-'+rev[:7]+'-'+args.route_mode+'-'+uuid4().hex[:6])
    (lab/'output').mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp,tempfile.TemporaryDirectory(dir=lab/'output') as staging:
        tree,_,_,guard=mygo.sources(Path(tmp),rev,PROJECT)
        source_dirty = overlay_working_sources(tree) if args.working_tree else None
        table=tree/'control/numbered_speed.inc'
        planner_sha256 = None
        app_sha256 = None
        if photo:
            app_sha256 = select_photo_build(tree)
        elif args.table is None:
            from plan_numbered_speed import generate,PROFILES
            params=PROFILES[args.profile]
            generate(*params[:6],table,params[6],vertices,cfg if args.profile=='field-sprint40' else None)
            planner_sha256=sha(Path(__file__).with_name('plan_numbered_speed.py'))
        else:
            shutil.copyfile(args.table,table)
        route_plan_sha256 = sha(tree/'control/route_plan.c') if photo else None
        profile_sha256 = route_plan_sha256 if photo else sha(table)
        exe=mygo.build(Path(tmp),tree,1,guard,True,numbered_course=True)
        if photo and PHOTO_BUILD_MARKER not in exe.read_bytes():
            raise RuntimeError('Track Lab executable does not contain the compiled photo-mode marker')
        exe_sha = sha(exe)
        if args.expect_executable_sha256 is not None and exe_sha != args.expect_executable_sha256.lower():
            p.error(f'Host executable SHA-256 mismatch. Got {exe_sha}')
        stage=Path(staging)/'batch'
        dest=args.scratch or stage/'run-01'
        dest.mkdir(parents=True,exist_ok=True)
        if photo:
            label='照片转向表 · 40 圈/秒'
        elif args.table is None:
            label={'balanced40':'40 圈/秒 · 15 秒目标','sprint40':'40 圈/秒 · 冲刺对照',
                   'field-sprint40':'40 圈/秒 · d481535 冲刺实测适配','probe50':'50 圈/秒 · 10 秒探索'}[args.profile]
        else:
            label=f'{args.profile} · 固定速度表 {profile_sha256[:8]}'
        label+=f' · 相机 {cfg["camera_period_ms"]} ms / 帧龄 {cfg["capture_age_ms"]} ms'
        if 'camera_phase_ms' in cfg:
            label+=f' · 交付相位 {cfg["camera_phase_ms"]} ms'
        label+=f' · IMU {cfg["imu_period_ms"]:g} ms / ±{cfg["gyro_limit_dps"]:g}°/s'
        if args.lateral_limit:label+=f' · 侧向上限 {args.lateral_limit:g} m/s²'
        if args.voltage: label+=f' · {args.voltage:g} V'
        if cfg.get('physics_id'):label+=' · '+cfg['physics_id']
        if args.yaw_response: label+=f' · 偏航响应 {args.yaw_response:.0%}'
        scenario=dict(label=f'MyGo {rev[:7]} · {course["id"]} · 红线 1–24 · {label}',version=rev,enabled=1,
                      press_s3=True,limit_ms=100000,high_speed=True,clock_step_ms=1,trace_period_ms=5)
        case = 'mygo-photo-40' if photo else ('mygo-numbered-50' if args.profile=='probe50' else 'mygo-numbered-40')
        virtual_board = lab/'mygo_board.c'  # Identified by the archived Track Lab reproduce.py.
        provenance=dict(revision=rev,case=case,route_mode=args.route_mode,
                        compile_defines={'MYGO_ROUTE_PLAN_MODE': int(photo), 'MYGO_NUMBERED_COURSE': 1},
                        route_mode_evidence='compiled-app-marker' if photo else 'firmware-default',
                        source='working-tree' if args.working_tree else 'revision',
                        working_tree_status=source_dirty,firmware_source_sha256=firmware_source_hash(tree),
                        adapted_app_sha256=app_sha256,speed_profile='photo40' if photo else args.profile,
                        camera_timing=args.camera_timing,camera_overrides=overrides,
                        **{key: cfg.get(key) for key in timing},
                        table_source=None if photo else ('fixed' if args.table is not None else 'generated'),
                        table_filename=None if photo else (args.table.name if args.table is not None else table.name),
                        profile_sha256=profile_sha256,planner_sha256=planner_sha256,
                        route_plan_sha256=route_plan_sha256,
                        virtual_board_sha256=sha(virtual_board) if virtual_board.is_file() else None,
                        plant_sha256=sha(lab/'plant.py'),host_executable_sha256=exe_sha,
                        model_sha256=model_sha,resolved_config_sha256=json_sha(cfg),
                        scenario_sha256=json_sha(scenario),map_id=course['id'],physics_id=cfg.get('physics_id'),
                        course_sha256=sha(lab/'maps'/course['id']/'course.json'),
                        lab_inputs_sha256={name:sha(lab/name) for name in required},
                        runner_sha256=sha(Path(__file__)),texture_sha256=sha(lab/course['texture']),
                        clock_step_ms=scenario['clock_step_ms'],trace_period_ms=scenario['trace_period_ms'],
                        imu_period_ms=cfg['imu_period_ms'],gyro_limit_dps=cfg['gyro_limit_dps'])
        run=mygo.simulate(exe,cfg,dest,case,scenario,None if args.scratch else compile_probe(Path(tmp),tree))
        summary = run['summary']
        if photo and (run.get('case') != case or summary.get('case') != case or run.get('version') != rev):
            raise RuntimeError('Track Lab did not return the requested photo case and firmware revision')
        for key in timing:
            if key in overrides and summary.get(key) != cfg[key]:
                raise RuntimeError(f'Track Lab did not confirm {key}={cfg[key]}; summary reported {summary.get(key)!r}')
        result=score(run,vertices,gates,turns)
        if not photo:
            result['ideal_fixed_path_floor_at_1g_s']=ideal_travel_floor(table,
                        50 if args.profile=='probe50' else 40,cfg['diameter_m'],cfg['effective_track_m'],9.81)
        result['provenance']=provenance
        run['provenance']=provenance
        run['replay_inputs'] = dict(model=cfg, scenario=scenario)
        times={g['marker']:g['t'] for g in result['gates']}
        markers=[dict(x=x,y=y,t=times.get(n),heading=heading) for n,(x,y,heading) in enumerate(gates,1)]
        run['numbered_course']=dict(gates=result['gates'],markers=markers,turns=turns,vertices=vertices)
        run['summary']['lap']=result['passed']
        if result['passed']:
            run['outcome']=run['summary']['result']='24 个路标按序通过，22 个弯后返回起点停车'
        for e in run['summary']['phases']:
            if e['phase']=='左转' and e['corners']<len(turns):
                e['phase']='左转' if turns[e['corners']]=='L' else '右转'
        (dest/'audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
        if args.scratch:
            (dest/'debug.json').write_text(json.dumps(run,ensure_ascii=False),encoding='utf8')
        else:
            draw_track(lab,dest,run,course)
            assert len(run['vision']) and all((dest/(run['atlas']+f'-{i}.jpg')).is_file()
                       for i in {f['tile']//128 for f in run['frames'] if 'tile' in f})
            metadata=dict(batch_time=stamp.strftime('%Y-%m-%d %H:%M:%S'),ordinal=1,started_at=stamp.isoformat(),
                          revision_time=int(subprocess.check_output(['git','show','-s','--format=%ct',rev],cwd=PROJECT,timeout=15)),
                          **provenance)
            entry=save_trial(dest,batch/dest.name,run,metadata)
            publish_batch(stage,batch,[entry])
            print(batch/'run-01/index.html')
        s=run['summary']
        print(f"passed={result['passed']} gates={len(result['gates'])} turns={len(result['turns'])}",
              {k:s[k] for k in ('fault','time_s','distance_m','distance_to_start_m','corners','peak_sampled_mean_wheel_rps')})
if __name__=='__main__':
    main()
