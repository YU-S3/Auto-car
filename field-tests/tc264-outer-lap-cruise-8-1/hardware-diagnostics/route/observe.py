"""Hot-read the route dashboard, camera, and output pads, without changing target state."""
import argparse
import csv
import json
from pathlib import Path
import struct
import sys
import tempfile
import time
from PIL import Image
sys.path.insert(0,str(Path(tempfile.gettempdir())/"wenjie-tas-host-build"))
from frameio import m,reg,read

header="magic calls frames last_tick sensor key bursts bad_frames".split()
view="valid near_x far_x elbow_y side_y diode_y threshold support".split()
state=("phase fault age_ms motion_ms left0 right0 approach_count confirmations misses no_motion "
       "last_left last_right fresh press_state press_ms released_ms seen_branch diode_at_start left_command right_command").split()
def dashboard():
    words=struct.unpack("<8I28i",read(0x7000c000,144))
    return dict(zip(header+view+state,words))
def snapshot():
    d=dashboard();d.update(cores=[m.corestate(i) for i in (0,1)],stage=hex(reg(0x7000d080)),trap=reg(0x7000d094),
                            data_error=hex(reg(0xf8819018)),error_address=hex(reg(0xf881901c)),pc=hex(reg(0xf881fe08)),
                            ips_frames=reg(0x7000d00c),battery_cv=reg(0x7000d024),pads=reg(0xf003b124)&0x1e00,
                            fan=reg(0xf003c124)&4,marks=list(struct.unpack("<5I",read(0x60010100,20))),
                            dma=[hex(reg(a)) for a in (0xf0010000,0xf0010124,0xf0011124,0xf0011e10,0xf0011e14,0xf00120ac)])
    names=("ready period ticks last_tick fresh_view duty_l_permille duty_r_permille imu_samples imu_tick "
           "yaw_cdps gyro_bias gravity_x gravity_y gravity_z bias_samples moving reserved "
           "internal_l_permille internal_r_permille ax ay az gx gy gz left_total right_total "
           "peak_l_permille peak_r_permille").split()
    d["motion"]=dict(zip(names,struct.unpack("<9I20i",read(0x7000c200,116))))
    d["yaw_goal_cdps"],d["heading_mdeg"],d["pivot_start_mdeg"]=struct.unpack("<3i",read(0x7000c090,12))
    if 0x52544532<=d["magic"]<=0x52544540:
        offset=0xb4 if d["magic"]>=0x52544534 else 0xac
        d["fan_permille"],d["internal_fan_permille"],d["trace_count"]=struct.unpack("<3I",read(0x7000c200+offset,12))
        if d["magic"]==0x52544535:
            d["fan_checked"],d["trial_state"],d["trial_start"],d["trial_ms"]=struct.unpack("<4I",read(0x7000c2cc,16))
        elif d["magic"]>=0x52544536:
            d["fan_checked"],d["next_wheel_tick"],d["max_wheel_gap_ms"],d["missed_wheel_slots"]=struct.unpack("<4I",read(0x7000c2cc,16))
        if d["magic"]>=0x52544537:
            d["approach_samples"]=d["motion"].pop("reserved")
        if d["magic"]>=0x52544538:
            lap="corners origin first_leg bottom_entry return_leg finish_at".split()
            d["lap"]=dict(zip(lap,struct.unpack("<6i",read(0x7000c09c,24))))
        if 0x52544539<=d["magic"]<=0x52544540 and reg(0x7000c800)==0x49434f31:
            values=struct.unpack("<10I5i",read(0x7000c800,60))
            names="none lamp diode capacitor battery switch resistor unknown".split()
            d["icons"]={"events":values[1],"counts":dict(zip(names,values[2:10]))}
            buffer=read(0x7000c83c,24*16)
            d["icons"]["recent"]=[dict(zip(("kind","corner","odo","frame"),
                struct.unpack_from("<4i",buffer,i%24*16))) for i in range(max(0,values[1]-24),values[1])]
    if d["magic"]>=0x5254453a:
        d["guide_horizon_ms"]=d.pop("diode_at_start")
    if 0x5254453f<=d["magic"]<=0x52544540:
        d["upper_history"]=dict(zip(("tick","odo","far_x","heading_mdeg","confirmations","renewals"),
            struct.unpack("<I4iI",read(0x7000c2f4,24))))
    return d
def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder",type=Path);ap.add_argument("--seconds",type=int,default=5)
    ap.add_argument("--gap-counters",action="store_true",help="read recovery counters on gap/smooth firmware")
    args=ap.parse_args();folder=args.folder;folder.mkdir(parents=True,exist_ok=True)
    try:
        if not m.start() or reg(0xf0036140)!=0x05476852:raise RuntimeError("target unavailable")
        addresses=(0xf0036050,0xf0036030,0xf0036034,0xf0036100,0xf0036104,0xf0036108,
                   0xf00360f0,0xf00360f4,0xf00360f8,0xf881fe24,0xf881fe04,0xf881fe08,
                   0xf003b510,0xf003b518,0xf003b524,0x7000d084,0x7000d088,0x7000d08c,
                   0xf00207ac,0xf0011e10,0xf0011e14)
        (folder/"startup-regs.json").write_text(json.dumps({hex(a):hex(reg(a)) for a in addresses},indent=2))
        end=time.monotonic()+args.seconds;data=[]
        while time.monotonic()<end:
            item=snapshot()
            if args.gap_counters:
                edge,gap=struct.unpack("<2I",read(0x7000c0f0 if item["magic"]>=0x5254453a else 0x7000c0e4,8))
                item.update(edge_recovery_decisions=edge,gap_recovery_decisions=gap)
            data.append(item);time.sleep(.26)
        (folder/"telemetry.json").write_text(json.dumps(data,indent=2))
        last=data[-1]
        if 0x52544539<=last["magic"]<=0x52544540 and last["phase"] in (5,6):
            decision=struct.Struct("<I8b2BH")
            history=read(0x7000c400,32*decision.size)
            pairs=struct.unpack("<32b",read(0x7000c600,32)) if last["magic"]>=0x5254453f else ()
            times=list(struct.iter_unpack("<3H",read(0x7000c620,192))) if last["magic"]==0x52544540 else []
            with (folder/"decisions.csv").open("w",newline="") as out:
                w=csv.writer(out)
                detailed=last["magic"]>=0x5254453a
                reasons={-1:"sensor_unavailable",-2:"dma_reset_timeout",-3:"no_complete_interval",
                         -4:"field_unpack_failed",-5:"readiness_gate",0:"no_line",1:"line",2:"partial",3:"paired_long_line",4:"paired_upper_line",5:"paired_gap",6:"component_stem"}
                columns="call stm valid elbow_y side_y diode_y support preview_row phase misses confirmations corners preview_age_ms".split()
                w.writerow(columns+(["vision_status"] if detailed else [])+(["pair_result"] if pairs else [])+
                           (["capture_ms","vision_ms","template_ms"] if times else []))
                for i in range(max(0,last["calls"]-32),last["calls"]):
                    row=decision.unpack_from(history,(i&31)*decision.size)
                    w.writerow([i+1,*row]+([reasons.get(row[1],"unknown")] if detailed else [])+
                               ([pairs[i&31]] if pairs else [])+([t/10 for t in times[i&31]] if times else []))
        if last.get("trace_count",0) and last["phase"] in (5,6):
            n=last["trace_count"]
            wide=last["magic"]>=0x52544533
            balanced=last["magic"]>=0x52544534
            fmt=struct.Struct("<I2i6h6BbB2h" if balanced else "<I2i6h4B" if wide else "<I8h4B")
            slots=448 if "approach_samples" in last else 384 if wide else 256
            size=fmt.size*slots
            buf=b"".join(read(0x70006000+i,min(512,size-i)) for i in range(0,size,512))
            groups={"motion.csv":[i&255 for i in range(max(0,n-256),n)]}
            if wide:groups["launch.csv"]=range(256,256+min(n,128))
            if "approach_samples" in last:
                count=last["approach_samples"]
                groups["approach.csv"]=[384+(i&63) for i in range(max(0,count-64),count)]
            for filename,indices in groups.items():
                with (folder/filename).open("w",newline="") as out:
                    names="stm speed_l_mrps speed_r_mrps duty_l_permille duty_r_permille goal_l_mrps goal_r_mrps battery_cv fan_permille phase fault misses support"
                    if balanced:names+=" near_x far_x balance_l_permille assist_mask yaw_cdps yaw_goal_cdps"
                    detailed=last["magic"]>=0x5254453b
                    w=csv.writer(out);w.writerow(names.split()+(["guide_cut"] if detailed else []))
                    for i in indices:
                        row=list(fmt.unpack_from(buf,i*fmt.size))
                        if detailed:
                            row.append(("none","no_reference","age","distance","heading")[row[16]>>4])
                            row[16]&=15
                        w.writerow(row)
        if 0x52544531<=last["magic"]<=0x52544540 and last["frames"]:
            for _ in range(12):
                idx=reg(0x7000c008)
                raw=b"".join(read(0x70003000+i,min(1024,11520-i)) for i in range(0,11520,1024))
                if reg(0x7000c008)==idx:
                    Image.frombytes("L",(96,120),raw).save(folder/"analysis-frame.png");break
        print("first",data[0]);print("last",data[-1])
    finally:m.finish()
if __name__=="__main__":main()
