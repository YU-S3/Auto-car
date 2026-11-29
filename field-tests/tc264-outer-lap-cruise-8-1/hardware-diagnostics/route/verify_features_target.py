"""Invoke the flashed vision entry with retained camera fields and no actuation callback."""
from pathlib import Path
import importlib.util
import json
import re
import struct
import subprocess
import sys
import tempfile
import time
from PIL import Image
from install import ROOT,HERE,BASE,WHEELS,sha,require,open_board,levels,get,m,reg
from build_flash import TOOLS
from program_module_ram import reset_to_standby
from replay_nodes import collect

def main(folder):
    manifest=json.loads((folder/"verified.json").read_text())
    open_board()
    try:
        require(sha(get(BASE,16384))==manifest["readback"] and
            sha(get(manifest["feature_base"],manifest["feature_bytes"]))==manifest["feature_sha256"],"installed images")
        require(reg(0x7000c040)==0 and levels()==[0,0] and reg(0xf003c024)&128,"standby, outputs, key")
    finally:m.finish()
    with tempfile.TemporaryDirectory() as d:
        d=Path(d)
        elf=HERE/"flash/route.elf"
        def run(name,*args):return subprocess.check_output([TOOLS/(name+".exe"),*map(str,args)],cwd=d)
        symbols=run("tricore-elf-objdump","-t",elf).decode("ascii",errors="replace")
        decide=int(re.search(r"(?m)^(\w+) .*\broute_decide\r?$",symbols)[1],16)
        run("tricore-elf-objcopy","-j",".payload","-O","binary",elf,"payload.bin")
        payload=(d/"payload.bin").read_bytes()
        # CPU0 is halted with IRQs disabled. Overlay only the inactive dashboard
        # main function. The probes call pure geometry and route_decide only.
        # PORST reloads the verified payload before the application resumes.
        dashboard=re.search(r"(?m)^(\w+) g\s+F .payload\s+(\w+) telemetry\r?$",symbols)
        probe_address=int(dashboard[1],16);probe_limit=probe_address+int(dashboard[2],16)
        require(probe_address==0x70100000 and probe_limit<=decide,"independent probe storage")
        stub=d/"probe.c"
        stub.write_text("""
#include "vision.h"
#include "feature_api.h"
#define OUT ((volatile unsigned *)0x7000c800)
__attribute__((used,noreturn)) void probe(void){
    __asm__ volatile("disable":::"memory");
    RouteView view;int kind=0;unsigned t=*(volatile unsigned *)0xf0000010u;
    int gap=OUT[8];
    OUT[1]=FEATURE_API->analyse((const Pixel *)0x70006000,&view,!gap,&kind,0,0);
    if(gap)OUT[1]=FEATURE_API->recover((const Pixel *)0x70006000,&view,OUT[9],OUT[10],OUT[11],0);
    else if(!OUT[1]){
        OUT[1]=FEATURE_API->component((const Pixel *)0x70006000,&view,0);
    }
    OUT[2]=*(volatile unsigned *)0xf0000010u-t;OUT[3]=kind;
    OUT[4]=view.valid;OUT[5]=view.near_x;OUT[6]=view.far_x;OUT[7]=view.support;
    *(volatile RouteView *)0x7000c780=view;
    OUT[0]=0x50415353;__asm__ volatile("dsync":::"memory");for(;;){}
}""")
        (d/"p.ld").write_text("SECTIONS { .text "+hex(probe_address)+" : { *(.text*) } }")
        def compile_probe():
            run("cc1","-quiet","-std=gnu11","-Os","-mcpu=tc26xx","-ffreestanding","-I",HERE,
                "-DDECIDE_ADDRESS="+hex(decide),"-o","p.s",stub)
            run("tricore-elf-as","-mtc161","-o","p.o","p.s")
            run("tricore-elf-ld","--mcpu=tc161","-T","p.ld","-o","p.elf","p.o")
            run("tricore-elf-objcopy","-j",".text","-O","binary","p.elf","p.bin")
            dis=run("tricore-elf-objdump","-d","p.elf").decode()
            require(f"{probe_address:x} <probe>:" in dis,"entry")
            code=(d/"p.bin").read_bytes();require(probe_address+len(code)<=probe_limit,"probe size")
            return code
        code=compile_probe()
        stub.write_text("""
#include "vision.h"
#include "control.h"
#include "far_guide.h"
#define OUT ((volatile unsigned *)0x7000c800)
__attribute__((used,noreturn)) void probe(void){
    __asm__ volatile("disable":::"memory");
    /* Some called helpers specialize their sole production state address.
       CPU0 executes just this decision, with interrupts disabled and no PWM
       service. Both cases finish in the probe loop until the standby reset. */
    RouteControl *s=(RouteControl *)0x7000c040;
    RouteView a=*(RouteView *)0x7000c780,b=*(RouteView *)0x7000c7a0;
    typedef void (*Decide)(RouteControl *,RouteView,int,int,int,int,int,int,int);
    if(OUT[10]){
        /* Last stored miss on the second straight. Only the previous three
           missing decisions are known; do not manufacture their images. */
        s->phase=STRAIGHT;s->corners=2;s->left0=209245;s->right0=239755;
        s->last_left=377809;s->last_right=410443;s->misses=3;s->partial_ms=380;s->preview_ms=351;
        if(OUT[8]!=4 || OUT[9]!=4 || !agree_on_guide(a,b))a.valid=0;
        ((Decide)DECIDE_ADDRESS)(s,a,1,0,788,83,377809,410443,0);
    }else{
    s->phase=PIVOT;s->corners=2;s->left0=452318;s->right0=493654;s->heading_mdeg=89163;s->yaw_goal=2800;
    if(OUT[8]==OBJECT_GUIDE && OUT[9]==OBJECT_GUIDE && agree_on_guide(a,b))s->paired_edges=MATCHING_FIELDS;
    else a.valid=0;
    ((Decide)DECIDE_ADDRESS)(s,a,1,0,781,73,455960,511014,1);
    }
    __asm__ volatile("dsync":::"memory");
    OUT[1]=s->phase;OUT[2]=s->fault;OUT[3]=s->corners;OUT[4]=s->left_command;OUT[5]=s->right_command;
    OUT[0]=0x50415353;__asm__ volatile("dsync":::"memory");for(;;){}
}""")
        decision_code=compile_probe()
        node=d/"node.exe";host=d/"feature.exe"
        for src,out in (("node_probe.c",node),("test_features.c",host)):
            subprocess.run(["gcc","-std=c11","-O2",HERE/src,"-o",out],check=True)
        docs=ROOT/"docs/diagnostics"
        imgs={"stop":Image.open(docs/"route-trial/ground-outer-lap-8-tight-arc-1-run1/analysis-frame.png").convert("L").tobytes()}
        for src,name,i,im in collect(node,docs):
            if src=="camera" and name not in imgs:imgs[name]=im.tobytes()
        imgs["blank"]=bytes(11520)
        for idx in (1,2):
            imgs[f"third-field-{idx}"]=Image.open(docs/f"route-trial/ground-outer-lap-8-contour-1-run1/capture-field-{idx}.png").tobytes()
        blind=bytearray(imgs["third-field-1"]);blind[:34*96]=bytes(34*96)
        imgs["no-far-stem"]=bytes(blind)
        pc={name:list(map(int,subprocess.check_output([host,"far"],input=im).split())) for name,im in imgs.items()}
        history={}
        for i in (1,2):
            name=f"edge-stop-{i}"
            imgs[name]=Image.open(docs/f"route-trial/ground-outer-lap-8-far-guide-1-read1/field-{i}.png").tobytes()
            history[name]=(75,78,0)
        for name,start,end in (("tape-gap",42,68),("missing-near",65,120)):
            imgs[name]=b"".join(bytes((215 if 44<=x<52 and not start<=y<end else 30 for x in range(96))) for y in range(120))
            history[name]=(48,48,0)
        gap_exe=d/"gap.exe"
        subprocess.run(["gcc","-std=c11","-O2",HERE/"test_gap.c","-o",gap_exe],check=True)
        for name,(near,far,leaving) in history.items():
            pc[name]=list(map(int,subprocess.check_output([gap_exe,str(near),str(far)],input=imgs[name]).split()))
        require([pc[n][0] for n in history]==[4,4,5,0],"PC edge and gap gate")
        require(pc["third-field-1"][1]==pc["third-field-2"][1]==2 and pc["no-far-stem"][1]!=2,"PC evidence gate")
    build=Path(tempfile.gettempdir())/"wenjie-tas-host-build"
    spec=importlib.util.spec_from_file_location("bridge",build/"gpt-wheel-clock.py")
    hw=importlib.util.module_from_spec(spec);spec.loader.exec_module(hw)
    require(hw.api.start(),"board link")
    results={}
    views={}
    try:
        require(hw.api.corestate(0)==1 and hw.api.corestate(1)==3,"standby cores")
        hw.halt(0);require(hw.api.list_context(),"context registers")
        hw.context("ICR",hw.context("ICR")&~0x8000)
        for i in range(0,len(payload),512):
            chunk=payload[i:i+512]
            require(hw.read(0x70100000+i,len(chunk))==chunk,"running geometry code differs from ELF")
        hw.write(probe_address,code);require(hw.read(probe_address,len(code))==code,"probe")
        def run_probe():
            hw.context("A10",0x7000ef00);hw.context("PC",probe_address)
            require(hw.api.runcore(0),"run replay")
            deadline=time.monotonic()+2
            while hw.reg(0x7000c800)!=0x50415353 and time.monotonic()<deadline:time.sleep(.005)
            hw.halt(0);require(hw.reg(0x7000c800)==0x50415353,"replay completion")
            require(not (hw.reg(0xf003b124)&0x1e00 or hw.reg(0xf003c124)&4),"outputs")
        for name,im in imgs.items():
            for i in range(0,len(im),512):
                hw.write(0x70006000+i,im[i:i+512])
                require(hw.read(0x70006000+i,len(im[i:i+512]))==im[i:i+512],"pixels")
            mode=(1,*history[name]) if name in history else (0,0,0,0)
            hw.write(0x7000c800,bytes(32)+struct.pack("<4I",*mode));run_probe()
            done,proof,ticks,kind,valid,near,far,support=struct.unpack("<8I",hw.read(0x7000c800,32))
            match=([proof,near,far]==pc[name][:3] if name in history else [kind,proof,near,far,support]==pc[name])
            require(done==0x50415353 and match,"target-PC mismatch: "+name)
            results[name]=dict(input_sha256=sha(im),icon=kind,paired=proof,valid=valid,near_x=near,far_x=far,
                               support=support,stm_ticks=ticks,ms_50MHz=ticks/50000)
            views[name]=hw.read(0x7000c780,32)
        hw.write(probe_address,decision_code)
        require(hw.read(probe_address,len(decision_code))==decision_code,"decision probe")
        decisions={}
        for first,other,straight in (("third-field-1","third-field-2",0),("third-field-1","no-far-stem",0),
                                     ("edge-stop-1","edge-stop-2",1),("edge-stop-1","missing-near",1)):
            hw.write(0x7000c040,bytes(256))
            hw.write(0x7000c780,views[first]+views[other])
            hw.write(0x7000c800,bytes(32)+struct.pack("<3I",results[first]["paired"],results[other]["paired"],straight))
            run_probe()
            phase,fault,corners,left,right=struct.unpack("<5I",hw.read(0x7000c804,20))
            if other=="third-field-2":require((phase,fault,corners,left,right)==(1,0,3,3006,3148),
                f"exact handoff: {(phase,fault,corners,left,right)}")
            elif not straight:require((phase,fault,corners,left,right)==(6,6,2,0,0),"missing forward stem")
            elif other=="edge-stop-2":require((phase,fault,corners)==(1,0,2) and 0<right<left and left+right<=6000,"edge correction")
            else:require((phase,fault,left,right)==(6,4,0,0),"fourth unsupported field")
            decisions[other]=dict(phase=phase,fault=fault,corners=corners,left_target_mrps=left,right_target_mrps=right)
        results["decision_replay"]=decisions
    finally:
        hw.api.finish()
        (folder/"target-camera-replay.json").write_text(json.dumps(results,indent=2))
        reset_to_standby()
    print(results)

if __name__=="__main__":main(Path(sys.argv[1]).resolve())

