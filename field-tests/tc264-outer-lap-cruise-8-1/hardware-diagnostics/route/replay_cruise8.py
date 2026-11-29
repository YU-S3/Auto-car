"""Compare setpoints and icon classification with the preceding flashed source."""
import csv
import json
from pathlib import Path
import shutil
import statistics
import subprocess
import sys
import tempfile
import zipfile

from replay_nodes import collect

HERE = Path(__file__).resolve().parent
TRIAL = HERE.parents[1] / "docs/diagnostics/route-trial"
OLD = "outer-lap-measured-guide-1"
GROUND = TRIAL / ("ground-" + OLD + "-run1")
BENCH = r'''
#include <windows.h>
#undef near
#undef far
#include <stdio.h>
#include <fcntl.h>
#include <io.h>
#include "features.c"
int main(void){
    static ScanRow rows[256][HEIGHT];
    static Pixel im[256][WIDTH*HEIGHT];int n=0;
    _setmode(_fileno(stdin),_O_BINARY);
    while(n<256 && fread(im[n],1,sizeof im[n],stdin)==sizeof im[n]){
        scan_contours(im[n],adaptive_cut(im[n]),rows[n],0);n++;
    }
    if(!n)return 2;
    LARGE_INTEGER f,t,u;QueryPerformanceFrequency(&f);
    volatile unsigned sum=0;
    for(int pass=0;pass<7;pass++){
        QueryPerformanceCounter(&t);
        for(int repeat=0;repeat<12;repeat++)for(int i=0;i<n;i++){
            int k=icon_class(rows[i],templates,sizeof templates/sizeof *templates,0);
            sum+=k;
            if(!pass && !repeat)printf("%d ",k);
        }
        QueryPerformanceCounter(&u);
        printf("\n%.4f",1e6*(u.QuadPart-t.QuadPart)/(f.QuadPart*12.*n));
    }
    printf("\n%u\n",sum);
    unsigned geometry=0;
    for(int pass=0;pass<7;pass++){
        QueryPerformanceCounter(&t);
        for(int repeat=0;repeat<8;repeat++)for(int i=0;i<n;i++){
            RouteView v;int icon=0;
#ifdef REUSE_CONTOURS
            int evidence=analyse(im[i],&v,FIND_COMPONENT,&icon,0);
#else
            int evidence=analyse(im[i],&v,0,&icon,0);
            if(!evidence)evidence=component_guide(im[i],&v,0);
#endif
            geometry=geometry*31u+evidence+v.valid+37*v.near_x+7*v.far_x+icon;
        }
        QueryPerformanceCounter(&u);
        printf("%.4f\n",1e6*(u.QuadPart-t.QuadPart)/(f.QuadPart*8.*n));
    }
    printf("%u\n",geometry);return 0;
}'''

def main(out):
    out.mkdir(parents=True,exist_ok=True)
    with (GROUND/"launch.csv").open() as f:
        rows=[{k:int(v) for k,v in r.items() if k!="guide_cut"} for r in csv.DictReader(f)]
    times=[round(((r["stm"]-rows[0]["stm"]) & 0xffffffff)/50000) for r in rows]
    payload="".join(f"{t} {r['near_x']} {r['far_x']} {r['support']} {r['yaw_cdps']} {r['fan_permille']}\n"
                    for t,r in zip(times,rows)).encode()
    with tempfile.TemporaryDirectory() as temp:
        tmp=Path(temp)
        with zipfile.ZipFile(TRIAL/OLD/(OLD+".zip")) as archive:
            for name in archive.namelist():
                if name.startswith("hardware-diagnostics/route/") and name.endswith((".h",".inc",".c")):
                    archive.extract(name,tmp)
        old=tmp/"hardware-diagnostics/route"
        def build(source,include,exe,*options):
            subprocess.run(["gcc","-std=c11","-O2",*options,"-I",include,source,"-o",exe],check=True)
        probe=tmp/"node.exe";build(HERE/"node_probe.c",HERE,probe)
        samples=collect(probe,TRIAL.parent)
        batch=b"".join(im.tobytes() for _,_,_,im in samples)
        (tmp/"bench.c").write_text(BENCH)
        shutil.copy(HERE/"replay_cruise8.c",tmp)
        result={};goals={};labels={};geometry={}
        for label,include in (("old",old),("new",HERE)):
            bench=tmp/(label+"-bench.exe");build(tmp/"bench.c",include,bench,*(["-DREUSE_CONTOURS"] if label=="new" else []))
            output=subprocess.check_output([bench],input=batch).decode().splitlines()
            labels[label]=output[0].split()
            result[label+"_template_us_per_field_pc"]=statistics.median(map(float,output[2:8]))
            result[label+"_follow_us_per_field_pc"]=statistics.median(map(float,output[-7:-1]))
            geometry[label]=output[-1]
            exe=tmp/(label+"-route.exe");build(tmp/"replay_cruise8.c",include,exe)
            trace=subprocess.check_output([exe,"launch"],input=payload).decode().splitlines()
            goals[label]=[tuple(map(int,line.split(",")[1:])) for line in trace]
            if label=="new":
                subprocess.run([exe,"finish"],input=(GROUND/"state.bin").read_bytes(),check=True)
                result["symbol_test"]=subprocess.check_output([exe,"symbols"]).decode().strip()
        assert labels["old"]==labels["new"] and len(labels["new"])==len(samples)
        assert geometry["old"]==geometry["new"]
        result["identical_icon_labels"]=len(samples)
        def mean_after(label):
            selected=[v for t,v in zip(times,goals[label]) if 2000<=t<=4000]
            return statistics.mean((l+r)/2000 for l,r in selected)
        result["old_mean_setpoint_2to4s"]=mean_after("old")
        result["new_mean_setpoint_2to4s"]=mean_after("new")
        assert result["new_mean_setpoint_2to4s"]>7.6
        with (out/"launch-replay.csv").open("w",newline="") as f:
            w=csv.writer(f);w.writerow("ms measured_L measured_R board_goal_L board_goal_R old_replay_L old_replay_R new_replay_L new_replay_R".split())
            for i,(t,r) in enumerate(zip(times,rows)):
                w.writerow([t,*[r[k] for k in ("speed_l_mrps","speed_r_mrps","goal_l_mrps","goal_r_mrps")],
                            *goals["old"][i],*goals["new"][i]])
    (out/"speed-test.json").write_text(json.dumps(result,indent=2))
    print(result)

if __name__=="__main__":main(Path(sys.argv[1]))
