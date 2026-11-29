"""Replay a retained symbol-side loss and straight-line speed commands, on PC only."""
import csv
import json
import subprocess
import sys
import tempfile
from pathlib import Path
from PIL import Image, ImageDraw, ImageOps
from replay_nodes import collect

HERE = Path(__file__).resolve().parent


def vision_replay(folder, temp):
    probe = temp / "edge.exe"
    decoder = temp / "decode.exe"
    for src, exe in (("replay_edge_recovery.c",probe), ("node_probe.c",decoder)):
        subprocess.run(["gcc","-std=c11","-O2",HERE / src,"-o",exe],check=True)
    def measure(im, previous):
        return list(map(int,subprocess.check_output([probe,*map(str,previous)],input=im.tobytes()).split()))
    primary = Image.open(folder / "field-1.png").convert("L")
    secondary = Image.open(folder / "field-2.png").convert("L")
    assert primary.tobytes()==Image.open(folder / "analysis-frame.png").tobytes()!=secondary.tobytes()
    prior = (75,78)  # last usable near/far in motion.csv before the four misses
    shots = {"primary":primary, "next VSYNC":secondary}
    for name, box in [("no far continuation",(0,0,96,32)), ("severed middle",(0,40,96,60)),
                      ("no near anchor",(0,81,96,120))]:
        im=primary.copy(); im.paste(0,box); shots[name]=im
    im=primary.copy()
    ImageDraw.Draw(im).rectangle((21,76,25,119),fill=255)
    shots["competing near stripe"]=im
    scores={name:measure(im,prior) for name,im in shots.items()}
    for name in ("primary","next VSYNC"):
        assert scores[name][:4]==[0,48,48,22] and scores[name][-1]==1
    assert all(scores[n][4]==0 for n in list(shots)[2:])
    scores["opposite history"]=measure(primary,(21,18))
    scores["horizontal mirror"]=measure(ImageOps.mirror(primary),(20,17))
    assert scores["opposite history"][4]==0 and scores["horizontal mirror"][-1]==1
    samples=collect(decoder,HERE.parents[1]/"docs/diagnostics")
    batch=b"".join(im.tobytes() for _,_,_,im in samples)
    hits=[]
    map_status={}
    for side in (prior,(20,17)):
        rows=subprocess.check_output([probe,*map(str,side)],input=batch).decode().splitlines()
        assert len(rows)==len(samples)
        for (src,name,i,_),row in zip(samples,rows):
            if side==prior and src=="map":
                counts=map_status.setdefault(name,[0,0,0])
                counts[int(row.split()[0])]+=1
            if int(row.split()[-1]):hits.append([src,name,i,side])
    out={"columns":["old_valid","old_near","old_far","support","edge_geometry","near","far","fallback"],
         "examples":scores,"archive_samples":len(samples),"archive_additional_accepts":hits,
         "map_existing_counts_invalid_full_partial":map_status}
    (folder/"edge-replay.json").write_text(json.dumps(out,indent=2))
    print("vision",scores,"archive additional accepts",hits)


def speed_replay(folder):
    with (folder/"motion.csv").open() as f:
        rows=[{k:int(v) for k,v in r.items()} for r in csv.DictReader(f)]
    # Retained suffix of STRAIGHT directly before the final fault.
    first=len(rows)-2
    while first and rows[first-1]["phase"]==1:first-=1
    rows=rows[first:]
    previous=rows[0]["stm"]
    fault_time=rows[-1]["stm"]
    limited=False
    stable=0.0
    ceiling=8.0
    output=[]
    for r in rows:
        dt=((r["stm"]-previous)&0xffffffff)/50e6
        previous=r["stm"]
        near=abs(r["near_x"]-48); far=abs(r["far_x"]-48)
        yaw=abs(r["yaw_cdps"])/100
        requested=(r["goal_l_mrps"]+r["goal_r_mrps"])/2000
        risk=bool(r["misses"]) or near>=18 or far>=18 or yaw>=90
        if risk:
            limited=True
            ceiling=3.0
        if limited:
            stable=stable+dt if (not r["misses"] and near<=10 and far<=10 and r["support"]>=45 and yaw<=40) else 0
            if stable>=0.30:
                ceiling=min(8.0,ceiling+6*dt)
                if ceiling==8:limited=False
        speed=min(requested,ceiling)
        if r["fault"] or not requested:assert speed==0
        output.append([round((r["stm"]-fault_time)/50e6,4),requested,speed,
                       r["speed_l_mrps"]/1000,r["speed_r_mrps"]/1000,r["yaw_cdps"]/100,
                       r["near_x"],r["far_x"],r["misses"],r["phase"],round(stable,3)])
    with (folder/"speed-command-replay.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("seconds_to_fault actual_mean_target candidate_mean_target measured_left measured_right measured_yaw_dps near_x far_x misses phase stable_s".split())
        w.writerows(output)
    event=next(row for row in output if -1.24<row[0]<-1.23)
    assert event[1]>7.8 and event[2]==3.0
    print("command replay",event)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family":["Microsoft YaHei","DejaVu Sans"],"axes.unicode_minus":False})
    fig,axes=plt.subplots(3,1,figsize=(9,6.6),sharex=True,layout="constrained")
    shown=[r for r in output if r[0]>=-2.0]
    x=[r[0] for r in shown]
    def column(i):return [r[i] for r in shown]
    axes[0].step(x,column(1),where="post",label="板上双轮平均目标",color="#24649b")
    axes[0].step(x,column(2),where="post",label="候选上限回放后的目标",color="#b24b13",linestyle="--")
    axes[1].plot(x,column(3),label="左轮编码器",color="#24649b")
    axes[1].plot(x,column(4),label="右轮编码器",color="#b24b13")
    axes[2].plot(x,column(5),label="陀螺仪偏航率",color="#4c477f")
    for ax,label in zip(axes,("目标（圈/秒）","轮速（圈/秒）","偏航率（°/秒）")):
        ax.set_ylabel(label);ax.grid(alpha=.23);ax.legend(loc="upper left",fontsize=9)
        ax.axvspan(-.345,0,alpha=.08,color="black")
    axes[2].set_xlabel("相对故障采样时间（秒）")
    fig.suptitle("第二弯后直道的最后两秒")
    fig.savefig(folder/"last-two-seconds.png",dpi=150)
    plt.close(fig)


if __name__=="__main__":
    folder=Path(sys.argv[1])
    with tempfile.TemporaryDirectory() as t:vision_replay(folder,Path(t))
    speed_replay(folder)
