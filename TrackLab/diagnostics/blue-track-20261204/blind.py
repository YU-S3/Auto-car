"""Replay the archived C revisions, reading their original trace ring in the host adapter."""
import argparse
from pathlib import Path
import csv
import json
import tempfile
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from calibrate import HERE, LAB, INPUT, REFERENCE, PROFILE, RUNS, read_run, rolling, save
import mygo
import run

DUMP = """
    static int dumped;
    if (vehicle.route.phase >= PARKED && !dumped) {
        FILE *f=fopen("blind-trace.csv","w"); if (!f) exit(2);
        fputs("s3_elapsed_ms,left,right,requested_pwm_L,requested_pwm_R,yaw_cdps,heading_mdeg,battery_cv,battery_min_cv,distance_mm,fault\\n",f);
        for(unsigned i=0;i<trace_count && i<TRACE_CAPACITY;i++) {
            const volatile VehicleTrace *p=&trace[i];
            fprintf(f,"%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\\n",
                (unsigned)(p->ms-vehicle.photo_start_ms),p->left,p->right,
                p->requested_pwm[0],p->requested_pwm[1],p->yaw_cdps,p->heading_mdeg,
                p->battery_cv,p->battery_min_cv,p->distance_mm,p->fault);
        }
        fclose(f);dumped=1;
    }
"""


def metrics(r,cfg,fan,summary=None):
    t=r["s3_elapsed_ms"]; use=(t>=560)&(t<=1140)
    pwm=np.column_stack((r["requested_pwm_L"],r["requested_pwm_R"]))*.1
    diff=pwm[use,1]-pwm[use,0]; freq=np.fft.rfftfreq(len(diff),.020)
    ps=abs(np.fft.rfft((diff-diff.mean())*np.hanning(len(diff))))**2
    power=ps[(freq>=14)&(freq<=22)].sum()
    rates=np.column_stack((r["left"],r["right"]))* .001
    # Both board versions converted wheel readings using the old fan-dependent
    # scale. Use this common observable for comparing the 2.5–2.9 m/s claim.
    scale=.9106477213888541-.40838449147170935*(fan-.50)
    return dict(cap_560_1140=int(np.sum(np.max(abs(pwm[use]),axis=1)>=85)),
        window_points=int(use.sum()),cap_all=int(np.sum(np.max(abs(pwm),axis=1)>=85)),
        peak_pwm=float(np.max(abs(pwm))),peak_board_mps=float(max(rates@rolling(cfg)*.5)*scale),
        freq_hz=float(freq[1+ps[1:].argmax()]),band_fraction=float(power/max(ps[1:].sum(),1e-12)),
        heading_deg=[float(r["heading_mdeg"].min()*.001),float(r["heading_mdeg"].max()*.001)],
        min_v=float(r["battery_min_cv"][-1]*.01),fault=int(r["fault"][-1]),samples=len(r),
        true_ground_peak_mps=None if summary is None else max(f["ground_speed_mps"] for f in summary["frames"]))


def build_blind(tmp,revision,fan,v):
    project=run.snapshot(tmp,revision,run.PROJECTS["mygo"])
    tree,_,guard=mygo.sources(tmp,project)
    board=tree/"track_lab_board.c";text=board.read_text(encoding="utf8")
    anchor="static void publish(void)\n{"
    assert text.count(anchor)==1
    board.write_text(text.replace(anchor,anchor+DUMP),encoding="utf8")
    flags=["MYGO_ENABLE_IPS=1","MYGO_STRAIGHT_2M_TEST=1",f"MYGO_FAN_PERMILLE={fan*10}",
           "MYGO_PWM_LIMIT=850",f"MYGO_BLIND_TARGET_MM_S={v}"]
    if fan==60:flags.append("MYGO_DEFAULT_MAX_WHEEL_MRPS=60000")
    exe=mygo.build(tmp,tree,1,guard,high_speed=True,photo_route=True,continuous=True,extra_defines=flags)
    return exe


def collect(repo):
    run.ROOT=repo
    cal=json.loads((HERE/"calibration.json").read_bytes())
    output=HERE/"closed";output.mkdir(exist_ok=True)
    scores={}
    for name in RUNS:
        old=name=="old50"; revision="220b178" if old else "ee428b2"
        fan=int(name[-2:]);v={50:1500,55:2500,60:3500}[fan]
        with tempfile.TemporaryDirectory() as scratch:
            tmp=Path(scratch);exe=build_blind(tmp,revision,fan,v)
            records={"real":read_run(name)};scores[name]={}
            for tag,path in (("legacy",REFERENCE),("blue",PROFILE)):
                cfg=json.loads(path.read_bytes()); cfg.update(camera_period_ms=20,capture_age_ms=15,field_gap_ms=20)
                if tag=="blue" and old:cfg.update(cal["old_battery"])
                # Historical coefficients stay intact. Set the starting ADC for a
                # fair within-run battery comparison when using the legacy plant.
                if tag=="legacy":cfg["open_voltage"]=float(records["real"]["battery_cv"][0]*.01)
                scenario=dict(version=revision,label=name,enabled=True,clock_step_ms=1,trace_period_ms=1,
                              high_speed=True,continuous=True,latest_field=True,limit_ms=10000)
                sim=mygo.simulate(exe,cfg,tmp,name,scenario)
                dest=output/f"{name}-{tag}.csv"
                dest.write_bytes((tmp/"blind-trace.csv").read_bytes())
                row=np.genfromtxt(dest,delimiter=",",names=True);records[tag]=row
                scores[name][tag]=metrics(row,cfg,fan/100,sim)
                pin_peak=max(max(abs(f["pl"]),abs(f["pr"])) for f in sim["frames"])
                scores[name][tag]["every_tick_applied_peak_pct"]=pin_peak
                t=records['real']['s3_elapsed_ms']; common=(t>=450)&(t<=row['s3_elapsed_ms'][-1])
                scores[name][tag]['aligned_wheel_mae_rps']=[float(np.mean(abs(np.interp(t[common],row['s3_elapsed_ms'],row[k])-records['real'][k][common]))*.001) for k in ['left','right']]
            scores[name]["real"]=metrics(records["real"],cfg,fan/100)
            plot(name,records,output)
    save(HERE/"closed-loop.json",scores)


def plot(name,records,output):
    fig,axes=plt.subplots(7,1,figsize=(9,11),sharex=True,layout="constrained")
    for tag,rows in records.items():
        color={"real":"#17273d","blue":"#007e72","legacy":"#c47323"}[tag]
        t=rows["s3_elapsed_ms"]/1000
        for ax,k,scale in zip(axes,["left","right","requested_pwm_L","requested_pwm_R","yaw_cdps","heading_mdeg","battery_cv"],[.001,.001,.1,.1,.01,.001,.01]):
            ax.plot(t,rows[k]*scale,color=color,lw=1.2,label=tag)
    for ax,label in zip(axes,["Left (rev/s)","Right (rev/s)","Left PWM (%)","Right PWM (%)","Filtered yaw (deg/s)","Heading (deg)","ADC (V)"]):
        ax.set_ylabel(label);ax.grid(alpha=.2)
    axes[0].legend(ncol=3);axes[0].set_title(f"{name}   measured / firmware closed loop")
    axes[-1].set_xlabel("Time from S3 (s)")
    fig.savefig(output/f"{name}-overlay.png",dpi=140);plt.close(fig)


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("firmware_repo",type=Path)
    collect(parser.parse_args().firmware_repo.resolve())
