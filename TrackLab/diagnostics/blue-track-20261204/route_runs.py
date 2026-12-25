"""Run each archived C revision in fixed and seeded photo scenarios, with capture-time truth."""
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
import argparse
import csv
import json
import os
import hashlib
import re
import subprocess
import sys
import numpy as np
from calibrate import LAB, PROFILE, REFERENCE, HERE, save
from observe_route import observe_sources
import run


def records(path):
    with path.open() as f:
        return [{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]


def summarize(batch,profile,revision,mode,repo):
    course=json.loads((LAB/"maps/dimensions-v2/course.json").read_bytes())
    corner=1000*course["vertices_m"][3][0];start=1000*course["start_x_m"]
    project=run.project_at(revision,run.PROJECTS["mygo"])
    header=subprocess.check_output(["git","-C",str(repo),"show",revision+":"+project+"/control/route_plan.h"]).decode()
    reasons=list(dict.fromkeys(re.findall(r"^\s*(PHOTO_REASON_[A-Z_]+)",header,re.M)))
    rows=[]
    for directory,result in zip(sorted(batch.glob("run-*")),json.loads((batch/"results.json").read_bytes()),strict=True):
        d=json.loads((directory/"telemetry.json").read_bytes());frames=d["frames"]
        poses=records(directory/"truth-pose.csv"); obs=records(directory/"truth-vision.csv")
        events=records(directory/"photo-events.csv");last=events[-1]
        t=[f["t"]*1000 for f in frames];xs=[f['x']*1000 for f in frames]
        rec=next((r for r in poses if r['step']==3 and r['phase']==3),None)
        lock=next((r for r in obs if rec and r['seq']==rec['lock_seq']),None)
        site=None; local=None; offset=None
        if lock:
            site=start-rec['lock_x']-corner
            local=site-(start-lock['x']-np.interp(lock['obs_ms'],t,xs))
            recovery=[np.interp(r['obs_ms'],t,xs)-corner for r in obs if r['phase']==3 and r['step']==3]
            if recovery:offset=float(np.median(recovery))
        trial=d["trial"]
        model_path=PROFILE if profile=="blue" else REFERENCE
        for key,source in (("model_sha256",model_path),("plant_sha256",LAB/"plant.py"),("dynamics_sha256",LAB/"body_dynamics.py")):
            expected=hashlib.sha256(source.read_bytes()).hexdigest()
            if trial[key]!=expected:
                raise ValueError(f"{batch}: simulated {key} differs from {source.name}")
        audit=json.loads((directory/"audit.json").read_bytes())
        first_missed=next((item["turn"] for item in audit["turns"] if not item["passed"]),None)
        braking_id=reasons.index("PHOTO_REASON_BRAKING_WINDOW")
        reason=int(last["reason"]); step=int(last["step"])
        fifth_seen=any(e['step']==6 for e in events)
        detail=dict(revision=revision,model=profile,disturbance=mode,**result,
                    terminal_step=step,reason=reasons[reason].removeprefix("PHOTO_REASON_") if reason<len(reasons) else reason,
                    last_ms=int(last['ms']),last_ports=int(last['ports']),last_range_mm=int(last['range_mm']),
                    range_error_mm=int(last['range_error_mm']),seen_turn5=fifth_seen,
                    fifth_braking_events=sum(e['step']==6 and e['reason']==braking_id for e in events),
                    first_missed_map_turn=first_missed,source_tree=trial["source_id"],
                    model_sha256=trial["model_sha256"],plant_sha256=trial["plant_sha256"],dynamics_sha256=trial["dynamics_sha256"],
                    third_row=lock['cy'] if lock else None,third_lock_error_mm=site,
                    third_frame_range_error_mm=local,third_exit_offset_mm=offset,
                    frame_sha256=d["trial"]["frames_sha256"],batch=batch.name)
        rows.append(detail)
    return rows


def single(repo,revision,profile,mode):
    run.ROOT=repo
    run.mygo.sources=partial(observe_sources,run.mygo.sources)
    original=run.run
    def collect(*args,**kwargs):
        result=original(*args,**kwargs)
        save(HERE/f"route-{revision}-{profile}-{mode}.json",summarize(result[0],profile,revision,mode,repo))
        return result
    run.run=collect
    sys.argv=["run.py","--revision",revision,"--model",str(PROFILE if profile=="blue" else REFERENCE),
              "--mode","photo","--continuous","20","15"]
    if mode=="fixed":sys.argv+=["--fixed"]
    else:sys.argv+=["--seeds","1","2","3","4","5","--straight-disturbance",mode]
    run.main()


def main():
    p=argparse.ArgumentParser();p.add_argument("repo",type=Path);p.add_argument("--one",nargs=3)
    args=p.parse_args();repo=args.repo.resolve()
    if args.one:
        single(repo,*args.one);return
    cases=[(rev,profile,mode) for rev in ["220b178","ee428b2"] for profile,mode in
           [("blue","fixed"),("blue","none"),("blue","matched"),("legacy","matched")]]
    def launch(case):
        env=dict(os.environ,OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
        subprocess.run([sys.executable,"-X","utf8",__file__,str(repo),"--one",*case],env=env,check=True)
    with ThreadPoolExecutor(max_workers=4) as pool:list(pool.map(launch,cases))


if __name__=="__main__":main()
