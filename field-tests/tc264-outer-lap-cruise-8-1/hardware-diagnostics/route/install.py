"""Replace the recognized monitor sector, retaining a checked recovery HEX."""
from pathlib import Path
import hashlib
import json
import subprocess
import sys
import tempfile
import time
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(HERE.parent/"live-ips"))
from build_flash import BASE,load_hex,write_hex
sys.path.insert(0,str(Path(tempfile.gettempdir())/"wenjie-tas-host-build"))
from frameio import m,read,reg
MONITOR="ba448e57e4dbcd78c4a7e4a9fbfbccfca43d5e8e9c8b517543a9e773a9a10cc8"
WHEELS="0aa3cd275f68de32562e0a707ef4a652f0d87313ae1af6060f1192a51b03081b"
def require(condition,msg):
    if not condition:raise RuntimeError(msg)
def get(a,n):return b"".join(read(a+i,min(512,n-i)) for i in range(0,n,512))
def sha(data):return hashlib.sha256(data).hexdigest()
def levels():return [(reg(a)|reg(a+0x24))&mask for a,mask in ((0xf003b100,0x1e00),(0xf003c100,4))]
def open_board():
    require(m.start() and reg(0xf0036140)==0x05476852,"target identity")
def verify(folder):
    image=load_hex(folder/"program-S0.hex")
    record=json.loads((folder/"preflight.json").read_text())
    require(len(image)==16384 and sha(image)==record["image"],"staged sector")
    open_board()
    try:
        actual=get(BASE,16384)
        require(actual==image and sha(get(0xa0240000,12752))==WHEELS,"independent readback")
        if "feature_sha256" in record:
            require(sha(get(record["feature_base"],record["feature_bytes"]))==record["feature_sha256"],"feature readback")
        require(levels()==[0,0],"post-program outputs")
        record.update(readback=sha(actual),outputs=levels(),cores=[m.corestate(i) for i in (0,1)])
        (folder/"verified.json").write_text(json.dumps(record,indent=2));print(record)
    finally:m.finish()
def main():
    folder=Path(sys.argv[1]).resolve()
    if sys.argv[2:]==["--verify-only"]:
        verify(folder);return
    previous=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else None
    folder.mkdir(exist_ok=False,parents=True)
    program=load_hex(HERE/"flash/route.hex")
    manifest=json.loads((HERE/"flash/route.json").read_text())
    require(sha(program)==manifest["sha256"],"payload manifest")
    expected=MONITOR
    if previous is not None:
        verified=json.loads((previous/"verified.json").read_text())
        # Earlier independent verifications stored the sector digest as "image".
        expected=verified.get("readback") or verified["image"]
        previous_sector=load_hex(previous/"program-S0.hex")
        require(len(previous_sector)==16384 and sha(previous_sector)==expected,"previous verified sector archive")
    app=ROOT/"hardware-drivers/AURIX-Flasher-3.1.0/app"
    sector=json.loads((app/"DeviceConfigs/TC26x_B_step_Extended_ADAS.json").read_text())["memory"][0]["logicalSectors"][0]
    require(int(sector["sectorStartAddress"],0)==BASE and int(sector["sectorSize"],0)==16384,"geometry")
    open_board()
    parked=False
    try:
        old=get(BASE,16384)
        require(sha(old)==expected and get(BASE,16384)==old,"previous program")
        require(sha(get(0xa0240000,12752))==WHEELS,"secondary wheel flash")
        feature={}
        if "feature_sha256" in manifest:
            module=(HERE/"flash/features.bin").read_bytes()
            require(sha(module)==manifest["feature_sha256"] and get(manifest["feature_base"],len(module))==module,"installed contour module")
            feature=dict(feature_base=manifest["feature_base"],feature_sha256=sha(module),feature_bytes=len(module))
        require(levels()==[0,0] and reg(0xf8002010)==0x01000000,"output/flash state")
        raw=[]
        for _ in range(60):
            val=reg(0xf00207ac);require((val&0x81f00000)==0x80b00000,"AN11")
            raw.append((val&4095)*36.3/4095);time.sleep(.005)
        require(7.2<=min(raw)<=max(raw)<=12.6,"battery range")
        image=program+old[len(program):]
        write_hex(folder/"restore-S0.hex",old);write_hex(folder/"program-S0.hex",image)
        require(load_hex(folder/"restore-S0.hex")==old and load_hex(folder/"program-S0.hex")==image,"backup HEX")
        require(m.corestate(1) in (2,3) and levels()==[0,0] and reg(0xf003c024)&128,"second core, S3 or output")
        if m.corestate(0)==1:
            require(m.stopcore(0),"park CPU0");parked=True
        require(m.corestate(0) in (2,3) and levels()==[0,0],"parked state")
        record=dict(previous=expected,program=sha(program),image=sha(image),volts=[min(raw),max(raw)],bytes=len(image),**feature)
        (folder/"preflight.json").write_text(json.dumps(record,indent=2))
    except BaseException:
        if parked:m.runcore(0)
        raise
    finally:m.finish()
    args=[str(app/"AURIXFlasher.exe"),"-hex",str(folder/"program-S0.hex"),"-id","0","-connect","0","-erase","on",
          "-prog","on","-ver","on","-ucb","off","-start","on","-log",str(folder/"flasher.xml")]
    proc=subprocess.run(args,cwd=app,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=150)
    (folder/"flasher-console.log").write_bytes(proc.stdout)
    require(proc.returncode==0,"programmer error; see flasher-console.log")
    time.sleep(2)
    verify(folder)
if __name__=="__main__":main()
