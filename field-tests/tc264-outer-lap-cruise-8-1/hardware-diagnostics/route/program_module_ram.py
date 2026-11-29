"""Run the fixed-sector iLLD command sequence if the stock FLAX worker trapped.
The original application is always restored by PORST from its verified S0.
"""
from pathlib import Path
import ctypes
import importlib.util
import json
import shutil
import subprocess
import sys
import tempfile
import time
from install import BASE,ROOT,HERE,levels,reg,get,m,open_board,sha,WHEELS,require
from build_flash import TOOLS,load_hex
from install_features import TARGET

def reset_to_standby():
    driver=ctypes.CDLL(str(Path(tempfile.gettempdir())/"wenjie-tas-host-build/route-reset.dll"))
    require(driver.start(),"reset link")
    try:require(driver.reset_run(1),"PORST")
    finally:driver.finish()
    time.sleep(3)

def verify_module_archive(archive, expected):
    """Trace each verified replacement to the original S7 blank check."""
    seen = set()
    while True:
        archive = archive.resolve()
        require(archive not in seen, "cycle in S7 archive history")
        seen.add(archive)
        proof = json.loads((archive / "verified.json").read_text())
        writer = json.loads((archive / "ram-write-result.json").read_text())
        image = (archive / "features.bin").read_bytes()
        require(proof["base"] == hex(TARGET) and
                sha(image) == expected == proof["readback"] == proof["program"] and
                writer["status"][0] == 6 and writer["status"][3] == len(image),
                "S7 archive contents or writer result")
        if "blank_status" in proof:
            require(proof["blank_status"][-1] == "0x1000100", "original S7 blank check")
            return
        expected = proof["previous_module"]
        require(sha((archive / "restore-features.bin").read_bytes()) == expected,
                "S7 archive recovery image")
        archive = Path(proof["original_allocation"])

def prepare_upgrade(folder,app_archive,module_archive):
    previous=json.loads((app_archive/"verified.json").read_text())
    backup=(module_archive/"features.bin").read_bytes()
    verify_module_archive(module_archive, previous["feature_sha256"])
    require(sha(load_hex(app_archive/"program-S0.hex"))==previous["readback"],"verified application archive")
    image=(HERE/"flash/features.bin").read_bytes()
    manifest=json.loads((HERE/"flash/route.json").read_text())
    require(manifest["feature_base"]==TARGET and sha(image)==manifest["feature_sha256"] and
            32<=len(image)<=0x4000 and len(image)%32==0 and image[:4]==backup[:4],"new S7 image")
    open_board()
    try:
        require(get(TARGET,len(backup))==backup and sha(get(BASE,16384))==previous["readback"] and
                sha(get(0xa0240000,12752))==WHEELS and levels()==[0,0] and reg(0xf003c024)&128,
                "installed firmware, sibling, outputs and key")
    finally:m.finish()
    folder.mkdir(parents=True,exist_ok=False)
    for name in ("features.bin","features.elf","features.hex","route.json"):
        shutil.copyfile(HERE/"flash"/name,folder/name)
    (folder/"restore-features.bin").write_bytes(backup)
    shutil.copyfile(module_archive/"features.hex",folder/"restore-features.hex")
    h=dict(base=hex(TARGET),previous=previous["readback"],program=sha(image),bytes=len(image),
           previous_module=sha(backup),original_allocation=str(module_archive))
    (folder/"preflight.json").write_text(json.dumps(h,indent=2))

def main(folder):
    h=json.loads((folder/"preflight.json").read_text())
    data=(folder/"features.bin").read_bytes()
    require(h["base"]==hex(TARGET) and h["program"]==sha(data),"sector and image")
    if "previous_module" in h:
        archive=Path(h["original_allocation"])
        backup=(folder/"restore-features.bin").read_bytes()
        verify_module_archive(archive, h["previous_module"])
        require(sha(backup)==h["previous_module"],"prior S7 recovery copy")
    else:require(h["blank_status"][-1]=="0x1000100","initial allocation proof")
    require(not (folder/"verified.json").exists() and not (folder/"ram-write-result.json").exists(),"inspect previous attempt")
    open_board()
    try:
        require(sha(get(BASE,16384))==h["previous"] and levels()==[0,0] and reg(0xf003c024)&128,"previous firmware or key")
        if "previous_module" in h:require(get(TARGET,len(backup))==backup,"current S7 differs from recovery copy")
    finally:m.finish()
    reset_to_standby()
    with tempfile.TemporaryDirectory() as temp:
        dest=Path(temp)
        def tool(name,*args):return subprocess.check_output([TOOLS/(name+".exe"),*map(str,args)],cwd=dest)
        (dest/"writer.ld").write_text("SECTIONS { .writer 0x70100000 : { KEEP(*(.entry)) *(.text*) } }")
        tool("cc1","-quiet","-std=gnu11","-Os","-mcpu=tc26xx","-ffreestanding","-fno-jump-tables","-o","w.s",HERE/"module_writer.c")
        tool("tricore-elf-as","-mtc161","-o","w.o","w.s")
        tool("tricore-elf-ld","--mcpu=tc161","-T","writer.ld","-o","w.elf","w.o")
        tool("tricore-elf-objcopy","-j",".writer","-O","binary","w.elf","w.bin")
        code=(dest/"w.bin").read_bytes()
        dis=tool("tricore-elf-objdump","-d","w.elf").decode()
        require("<module_writer>:" in dis and "call" not in dis and len(code)<2000,"RAM agent link")
        (folder/"ram-writer-disassembly.txt").write_text(dis)
    build=Path(tempfile.gettempdir())/"wenjie-tas-host-build"
    loader=importlib.util.spec_from_file_location("context_bridge",build/"gpt-wheel-clock.py")
    api=importlib.util.module_from_spec(loader);loader.loader.exec_module(api)
    require(api.api.start(),"board")
    result={}
    try:
        require(api.reg(0xf0036140)==0x05476852 and api.api.corestate(1)==3,"identity or CPU1")
        require(api.api.corestate(0)==1 and api.reg(0x7000c040)==0 and 0x52544539<=api.reg(0x7000c000)<=0x52544540,"verified old application in WAIT")
        volts=[]
        for _ in range(60):
            raw=api.reg(0xf00207ac);require(raw&0x81f00000==0x80b00000,"ADC")
            volts.append((raw&4095)*36.3/4095);time.sleep(.005)
        require(min(volts)>=7.2 and max(volts)<=12.6 and api.reg(0xf003c024)&128,"supply or S3")
        result["volts"]=[min(volts),max(volts)]
        api.halt(0);require(api.api.list_context(),"context")
        require(not (api.reg(0xf003b124)&0x1e00 or api.reg(0xf003c124)&4)
            and api.reg(0xf8002010)==0x01000000 and (api.context("PSW")>>10)&3==2,"pads, flash state or privilege")
        padded=code.ljust((len(code)+7)//8*8,b"\x00")
        for a,b in ((0x70006000,data),(0x70100000,padded),(0x7000c800,b"\x00"*12+len(data).to_bytes(4,"little")+b"\x00"*8)):
            for i in range(0,len(b),256):
                api.write(a+i,b[i:i+256]);require(api.read(a+i,len(b[i:i+256]))==b[i:i+256],"RAM staging")
        api.context("ICR",api.context("ICR")&~0x8000);api.context("PC",0x70100000)
        require(api.context("PC")==0x70100000 and api.api.runcore(0),"RAM writer entry")
        end=time.monotonic()+6
        while time.monotonic()<end and api.reg(0x7000c810)!=0x454e4431:time.sleep(.01)
        result["status"]=[api.reg(0x7000c800+i*4) for i in range(5)]
        result["fsr"]=hex(api.reg(0xf8002010));result["endinit"]=api.reg(0xf00360f0)&3
        require(result["status"][0]==6 and result["status"][4]==0x454e4431 and result["endinit"]==3,"writer status")
    finally:
        api.api.finish()
        (folder/"ram-write-result.json").write_text(json.dumps(result,indent=2))
        if result.get("status") and result["status"][0]==6 and not int(result["fsr"],16)&31:reset_to_standby()
    open_board()
    try:
        actual=get(TARGET,len(data))
        require(actual==data and sha(get(BASE,16384))==h["previous"] and sha(get(0xa0240000,12752))==WHEELS,"independent readback")
        require(levels()==[0,0],"outputs")
        h.update(readback=sha(actual),outputs=levels(),method="PF1/S7 RAM page writer, independent DAP read")
        (folder/"verified.json").write_text(json.dumps(h,indent=2));print(h)
    finally:m.finish()

if __name__=="__main__":
    folder=Path(sys.argv[1]).resolve()
    if len(sys.argv)==4:prepare_upgrade(folder,Path(sys.argv[2]).resolve(),Path(sys.argv[3]).resolve())
    main(folder)

