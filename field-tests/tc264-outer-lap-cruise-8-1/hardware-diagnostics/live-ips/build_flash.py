"""Build the standalone monitor entirely inside TC264 PF0/S0. No target access."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import runpy
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parent
BASE=0xa0000000
HEADER=bytes.fromhex("00000000700059b30000000000000000000000000000000064b81e799b47e186")
TOOLS=Path(os.environ.get("TRICORE_TOOLS",Path(os.environ["TEMP"])/"wenjie-tas-host-build/gpt-compiler"))


def record(address,kind,data):
    packet=bytes([len(data)])+address.to_bytes(2,"big")+bytes([kind])+data
    return ":"+(packet+bytes([-sum(packet)&255])).hex().upper()


def write_hex(file,data):
    lines=[record(0,4,(BASE>>16).to_bytes(2,"big"))]
    lines.extend(record(i,0,data[i:i+16]) for i in range(0,len(data),16))
    lines.append(record(0,1,b""))
    file.write_bytes(("\n".join(lines)+"\n").encode("ascii"))


def load_hex(path):
    data=bytearray();ended=False;base=None
    for line in path.read_text(encoding="ascii").splitlines():
        if ended or not line.startswith(":"):raise ValueError("unexpected HEX record")
        rec=bytes.fromhex(line[1:])
        count,at,kind=rec[0],int.from_bytes(rec[1:3],"big"),rec[3]
        if len(rec)!=count+5 or sum(rec)&255:raise ValueError("HEX checksum/size")
        if kind==4 and base is None and at==0 and count==2:
            base=int.from_bytes(rec[4:-1],"big")<<16
        elif kind==0 and base==BASE and at==len(data) and count:
            data.extend(rec[4:-1])
        elif kind==1 and at==0 and count==0:ended=True
        else:raise ValueError("unexpected HEX address/type")
    if not ended or data[:32]!=HEADER or not 32<len(data)<=0x4000:raise ValueError("S0 image bounds/header")
    return bytes(data)


def build(out,debug):
    out.mkdir(parents=True,exist_ok=True)
    runpy.run_path(str(ROOT/"layout.py"),run_name="__main__")
    with tempfile.TemporaryDirectory(prefix="wenjie-cold-") as tmp:
        stage=Path(tmp)
        def run(tool,*args):
            return subprocess.check_output([str(TOOLS/(tool+".exe")),*map(str,args)],cwd=ROOT)
        objects=[]
        for src in ("power_on.S","power_on.c","telemetry.c"):
            name=Path(src).name.replace(".","_")
            asm=src
            if src.endswith(".c"):
                asm=stage/(name+".s")
                run("cc1","-quiet","-std=gnu11","-O2","-mcpu=tc26xx","-ffreestanding",
                    "-fno-common","-fno-jump-tables","-msmall-data=1","-msmall-const=1",
                    "-DPOWER_ON_MONITOR=1",f"-DDEBUG_IPS={int(debug)}","-o",asm,src)
            obj=stage/(name+".o")
            run("tricore-elf-as","-mtc161","-o",obj,asm);objects.append(obj)
        elf=stage/"monitor.elf"
        run("tricore-elf-ld","--mcpu=tc161","-T","power_on.ld","-o",elf,*objects)
        name="monitor-ips" if debug else "monitor-headless"
        dis=run("tricore-elf-objdump","-d",elf).decode("ascii")
        # Reset initializes the CSA list. Allow direct calls within PSPR only.
        for line in dis.splitlines():
            if re.search(r"\s(?:f?call(?:a|i)?|jl(?:a|i)?)\s",line):
                match=re.search(r"^\s*([0-9a-f]+):.*?\s(?:call|fcall)\s+(?:0x)?([0-9a-f]+)\b",line)
                if not match or not all(0x70102000<=int(v,16)<0x70104000 for v in match.groups()):
                    raise RuntimeError("unexpected call: "+line)
        if not debug and ("page_bits" in run("tricore-elf-objdump","-t",elf).decode("ascii")
                          or "f003b5" in dis):raise RuntimeError("screen present in headless build")
        image_file=stage/"image.bin"
        run("tricore-elf-objcopy","-O","binary",elf,image_file)
        data=image_file.read_bytes()
        path=out/(name+".hex")
        write_hex(path,data)
        if load_hex(path)!=data:raise RuntimeError("HEX round trip")
        result=dict(image=path.name,DEBUG_IPS=int(debug),first=hex(BASE),last=hex(BASE+len(data)-1),
                    bytes=len(data),sha256=hashlib.sha256(data).hexdigest())
        (out/(name+".json")).write_text(json.dumps(result,indent=2),encoding="ascii")
        print(result)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--debug-ips",choices=(0,1),type=int,required=True)
    parser.add_argument("--output",type=Path,default=ROOT/"flash")
    args=parser.parse_args()
    build(args.output.resolve(),args.debug_ips)
