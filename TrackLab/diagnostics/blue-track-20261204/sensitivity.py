"""Check whether sub-frame timing uncertainty can explain the old-servo instability.

The encoder and heading increments observe the same 20 ms interval. Their
amplitude ratio constrains yaw gain at a given time constant independently of
the unresolved phase. Each candidate is exercised with the original C loop.
"""
import argparse
import copy
from concurrent.futures import ProcessPoolExecutor
import itertools
import tempfile
from pathlib import Path
import numpy as np
import json
from calibrate import HERE, PROFILE, RUNS, read_run, save
from blind import build_blind, metrics
import mygo
import run


def spectrum(x):
    return np.fft.rfft((x-x.mean())*np.hanning(len(x)))


def measured_modes(cfg):
    # Common pre-braking segment used for the oscillation comparison.
    bins=[]; motors=[]
    for name in RUNS:
        r=read_run(name); r=r[(r['s3_elapsed_ms']>=560)&(r['s3_elapsed_ms']<=1140)]
        f=np.fft.rfftfreq(len(r),.020);sel=(f>=14)&(f<=22)
        mt=[]
        for i,(w,u) in enumerate([("left","requested_pwm_L"),("right","requested_pwm_R")]):
            p=spectrum(r[u]*.001*r['battery_cv']*.01/8.3)
            s=spectrum(r[w]*.001)
            hz=f[sel][abs(p[sel]).argmax()]
            g=np.linalg.norm(s[sel])/np.linalg.norm(p[sel])
            # Compensate the wheel observer's 3 ms time constant.
            g*=np.sqrt(1+(2*np.pi*hz*.003)**2)
            mt.append(float(np.sqrt(max(0,(cfg['motor_rps_per_duty'][i]/g)**2-1))/(2*np.pi*hz)))
        motors.append(mt)
        if name.startswith("new"):
            k=(np.diff(r['count_R'])*cfg['m_per_count'][1]-np.diff(r['count_L'])*cfg['m_per_count'][0])/cfg['effective_track_m']
            g=np.deg2rad(.001*np.diff(r['heading_mdeg']))
            f=np.fft.rfftfreq(len(k),.020); sel=(f>=14)&(f<=22)
            bins.append((f[sel],abs(spectrum(k)[sel]),abs(spectrum(g)[sel])))
    return bins,motors


def cases():
    cfg=json.loads(PROFILE.read_bytes());bins,motors=measured_modes(cfg)
    for tau,delay,m in itertools.product((.01,.025,.04),(2.,6.,10.),("trace_fit","spectral_median","spectral_old")):
        # Independent gain-only solution at each requested time constant.
        basis=np.concatenate([x/np.sqrt(1+(2*np.pi*f*tau)**2) for f,x,y in bins])
        out=np.concatenate([y for f,x,y in bins]);eta=float(basis@out/(basis@basis))
        mt=cfg['motor_tau_s'] if m=="trace_fit" else (np.median(motors,axis=0).tolist() if m=="spectral_median" else motors[0])
        yield dict(tau=tau,delay=delay,eta=eta,motor_method=m,motor_tau=mt)


def evaluate(args):
    case_list,repo=args;run.ROOT=repo
    cfg=json.loads(PROFILE.read_bytes());old=json.loads((HERE/"calibration.json").read_bytes())["old_battery"]
    output=[]
    with tempfile.TemporaryDirectory() as scratch:
        tmp=Path(scratch)
        exe=build_blind(tmp,"220b178",50,1500)
        for case in case_list:
            c=copy.deepcopy(cfg);c.update(old,gyro_delay_ms=case["delay"],motor_tau_s=case["motor_tau"],
                camera_period_ms=20,capture_age_ms=15,field_gap_ms=20)
            c['body_yaw'].update(straight_kinematic_efficiency=case["eta"],straight_tau_s=case["tau"])
            sc=dict(version="220b178",label="identification",enabled=True,clock_step_ms=1,trace_period_ms=5,
                    high_speed=True,continuous=True,latest_field=True,limit_ms=10000)
            sim=mygo.simulate(exe,c,tmp,"blind",sc)
            row=np.genfromtxt(tmp/"blind-trace.csv",delimiter=",",names=True)
            output.append(dict(**case,**metrics(row,c,.5,sim)))
    return output


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("repo",type=Path);args=p.parse_args()
    all_cases=list(cases());jobs=4
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        results=sum(pool.map(evaluate,[(all_cases[i::jobs],args.repo.resolve()) for i in range(jobs)]),[])
    save(HERE/"sensitivity.json",results)
    for s in sorted(results,key=lambda x:abs(x['cap_560_1140']-15))[:5]:
        print({k:s[k] for k in ['tau','delay','eta','motor_method','cap_560_1140','peak_pwm','peak_board_mps','freq_hz']})
