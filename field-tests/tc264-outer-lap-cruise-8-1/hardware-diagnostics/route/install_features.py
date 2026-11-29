"""Install the contour module into a hardware-verified erased TC26x sector."""
from pathlib import Path
import json
import shutil
import subprocess
import sys
import time
from install import HERE,ROOT,WHEELS,BASE,get,levels,m,open_board,reg,require,sha
from frameio import wr
from build_flash import load_hex,record

TARGET=0xa011c000
FSR=0xf8002010

def verify_blank(log):
    pre=reg(FSR)
    require(pre==0x01000000,"pre-existing PMU flags")
    require(not (reg(0xf8002024)|reg(0xf800203c)) & (1<<7),"PF1 logical sector 7 protected")
    for address,value in ((0xaf00aa50,TARGET),(0xaf00aa58,1),(0xaf00aaa8,0x80),(0xaf00aaa8,0x5f)):
        wr(address,value)
    states=[]
    end=time.monotonic()+3
    while time.monotonic()<end:
        status=reg(FSR)
        if not states or states[-1]!=status:states.append(status)
        if status&0x067ff800 or (status&0x100 and not status&0x1f):break
        time.sleep(.001)
    log["blank_status"]=[hex(v) for v in states]
    if not status&0x1f:
        wr(0xaf005554,0xfa)
    require(status==pre|0x100 and reg(FSR)==pre,"sector not proven erased; no programming")

def main():
    dst,previous=(Path(x).resolve() for x in sys.argv[1:])
    manifest=json.loads((HERE/"flash/route.json").read_text())
    data=(HERE/"flash/features.bin").read_bytes()
    require(manifest["feature_base"]==TARGET and sha(data)==manifest["feature_sha256"] and
            8<len(data)<=0x4000 and len(data)%32==0,"feature manifest")
    expected=[record(0,4,(TARGET>>16).to_bytes(2,"big"))]
    expected += [record((TARGET&65535)+i,0,data[i:i+16]) for i in range(0,len(data),16)]
    require((HERE/"flash/features.hex").read_text().splitlines()==expected+[record(0,1,b"")],"HEX mismatch")
    sector=load_hex(previous/"program-S0.hex")
    require(sha(sector)==json.loads((previous/"verified.json").read_text())["readback"],"prior archive")
    app=ROOT/"hardware-drivers/AURIX-Flasher-3.1.0/app"
    config=json.loads((app/"DeviceConfigs/TC26x_B_step_Extended_ADAS.json").read_text())
    require(any(int(s["sectorStartAddress"],0)==TARGET and int(s["sectorSize"],0)==0x4000 and not s["restricted"]
            for s in config["memory"][0]["logicalSectors"]),"unsupported sector")
    dst.mkdir(parents=True,exist_ok=False)
    for name in ("features.bin","features.hex","features.elf","route.json"):
        shutil.copyfile(HERE/"flash"/name,dst/name)
    log=dict(base=hex(TARGET),program=sha(data),bytes=len(data),previous=sha(sector))
    open_board()
    stopped=False
    try:
        require(get(BASE,16384)==sector and sha(get(0xa0240000,12752))==WHEELS,"unexpected installed program")
        require(levels()==[0,0] and reg(0xf003c024)&128 and m.corestate(1) in (2,3),"key, outputs or CPU1")
        adc=[]
        for _ in range(60):
            raw=reg(0xf00207ac)
            require(raw&0x81f00000==0x80b00000,"AN11 conversion")
            adc.append((raw&4095)*36.3/4095);time.sleep(.005)
        log["volts"]=[min(adc),max(adc)]
        require(7.2<=min(adc)<=max(adc)<=12.6,"battery")
        if m.corestate(0)==1:
            require(m.stopcore(0),"park CPU0");stopped=True
        require(m.corestate(0) in (2,3) and levels()==[0,0],"parked outputs")
        verify_blank(log)
    except BaseException:
        if stopped:m.runcore(0)
        raise
    finally:
        m.finish()
        (dst/"preflight.json").write_text(json.dumps(log,indent=2))
    proc=subprocess.run([str(app/"AURIXFlasher.exe"),"-hex",str(dst/"features.hex"),"-id","0",
        "-connect","0","-erase","off","-prog","on","-ver","on","-ucb","off","-start","on",
        "-log",str(dst/"flasher.xml")],cwd=app,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=150)
    (dst/"flasher-console.log").write_bytes(proc.stdout)
    require(proc.returncode==0,"feature flash error; read the log before retrying")
    time.sleep(2)
    open_board()
    try:
        actual=get(TARGET,len(data))
        require(actual==data and get(BASE,16384)==sector and sha(get(0xa0240000,12752))==WHEELS,"independent readback")
        require(levels()==[0,0],"outputs after extension")
        log.update(readback=sha(actual),outputs=levels())
        (dst/"verified.json").write_text(json.dumps(log,indent=2));print(log)
    finally:m.finish()

if __name__=="__main__":main()

