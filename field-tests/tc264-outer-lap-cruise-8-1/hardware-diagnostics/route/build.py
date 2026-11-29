"""Build the standalone low-speed track trial, reusing the verified IPS monitor."""
from pathlib import Path
import hashlib
import json
import re
import shutil
import subprocess
import sys
import tempfile
import zlib
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
MON = HERE.parent / "live-ips"
sys.path.insert(0,str(MON))
import build_flash as flash
import layout

def pack(data):
    """Column-wise zero/literal runs for the 30-byte-wide IPS bitmap."""
    from itertools import groupby
    columns = b"".join(data[x::30] for x in range(30))
    out = bytearray()
    for literal, group in groupby(columns, key=bool):
        values = bytes(group)
        for i in range(0, len(values), 127):
            chunk = values[i:i+127]
            out.append(len(chunk) | (0 if literal else 128))
            if literal:
                out.extend(chunk)
    decoded = bytearray(len(data))
    pos = offset = 0
    while pos < len(out):
        tag = out[pos]
        pos += 1
        for _ in range(tag & 127):
            if tag < 128:
                decoded[offset] = out[pos]
                pos += 1
            offset += 30
            if offset >= len(data):
                offset -= len(data)-1
    assert decoded == data
    return out


def compressible_code(code):
    """Group identical TriCore branch targets before DEFLATE compression."""
    result=bytearray(code)
    offset=0
    while offset+3<len(result):
        if result[offset] in (0x6d,0x1d):
            disp=int.from_bytes(result[offset+2:offset+4],"little")
            result[offset+2:offset+4]=((disp+offset//2)&65535).to_bytes(2,"little")
            offset+=4
        else:
            offset+=2
    return result


def build():
    out=HERE/"flash";out.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="wenjie-route-") as tmp:
        root=Path(tmp);stage=root/"live-ips";stage.mkdir()
        for name in ("route","dual-wheel-sequence"):
            (root/name).mkdir()
        for name in ("vision.h","control.h","camera.h","drive.h","field.h","wheel_speed.h","motion.h","inflate.h","feature_api.h","icon_log.h","target_shape.h","far_guide.h","contours.h"):
            shutil.copyfile(HERE/name,root/"route"/name)
        for name in ("ips.h","labels.inc"):
            shutil.copyfile(HERE.parent/"dual-wheel-sequence"/name,root/"dual-wheel-sequence"/name)
        for name in ("telemetry.c","power_on.c"):shutil.copyfile(MON/name,stage/name)
        # Restore the known cold monitor's 20 KiB prefill. Frame ECC starts later.
        asm=(MON/"power_on.S").read_text().replace("_start:\n    disable","_start:\n    disable\n    j route_reset_guard\n.global route_memory_init\nroute_memory_init:")
        asm=asm.replace("monitor_fault:\n    disable","monitor_fault:\n    disable\n    movh.a %a3,0xf004\n    movh %d1,0x1e00\n    st.w [%a3]-20220,%d1")
        asm=asm[:asm.index("    /* Copy code from PFlash")]+"    j route_unpack\n"+asm[asm.index(".section .trap_table"):]
        asm=asm.replace("    st.w [%a3]-20220,%d1","    st.w [%a3]-20220,%d1\n    ld.w %d1,[%a3]-20200\n    movh %d2,0x0800\n    addi %d2,%d2,0x0800\n    andn %d1,%d1,%d2\n    st.w [%a3]-20200,%d1")
        asm=asm.replace("    st.w [%a3]-20200,%d1","    st.w [%a3]-20200,%d1\n    movh %d1,4\n    st.w [%a3]-16124,%d1\n    ld.w %d1,[%a3]-16112\n    movh %d2,8\n    andn %d1,%d1,%d2\n    st.w [%a3]-16112,%d1")
        (stage/"route.S").write_text(asm+"\n"+(HERE/"expiry.S").read_text())
        shutil.copyfile(HERE/"route.ld",stage/"route.ld")
        with (stage/"route_layout.inc").open("w") as f:
            for i in range(2):
                blob=pack(layout.layout(i).tobytes())
                print("packed IPS page",i,len(blob))
                f.write("static const unsigned char packed%d[]={%s};\n"%(i,",".join(map(str,blob))))
            f.write("static const unsigned char glyph"+(MON/"layout.inc").read_text().split("static const unsigned char glyph")[1])
            labels=[]
            for name in ("S3启动","直行","入弯","左转","终段","已停车","已中止","看白线"):
                im=Image.new("1",(48,16));layout.text(ImageDraw.Draw(im),(0,0),name,13);labels.append(im.tobytes())
            layout.write_array(f,"route_labels",labels)
        def run(name,*args):
            return subprocess.check_output([str(flash.TOOLS/(name+".exe")),*map(str,args)],cwd=stage)
        feature_base=0xa011c000
        run("cc1","-quiet","-std=gnu11","-Os","-mcpu=tc26xx","-ffreestanding","-fno-common",
            "-fno-jump-tables","-msmall-data=1","-msmall-const=1","-DFEATURE_TARGET","-o","features.s",HERE/"features.c")
        run("tricore-elf-as","-mtc161","-o","features.o","features.s")
        (stage/"features.ld").write_text("""SECTIONS {
          .features 0xa011c000 : { KEEP(*(.feature_entry)) *(.text*) *(.rodata*) *(.srodata*) *(.sdata2*) }
          .rw (NOLOAD) : { *(.data*) *(.sdata*) *(.bss*) *(COMMON) }
          ASSERT(SIZEOF(.rw)==0,"feature runtime state")
          ASSERT(SIZEOF(.features)<=0x4000,"feature sector overflow")
        }""")
        run("tricore-elf-ld","--mcpu=tc161","-T","features.ld","-o","features.elf","features.o")
        run("tricore-elf-objcopy","-j",".features","-O","binary","features.elf","features.bin")
        code=(stage/"features.bin").read_bytes()
        abi=int.from_bytes(code[:4],"little");entry=int.from_bytes(code[4:8],"little")
        if abi!=0x43565231 or not feature_base+8<=entry<feature_base+len(code):raise ValueError("feature entry")
        if int.from_bytes(code[8:12],"little")!=0x47415037 or any(
            not feature_base+32<=int.from_bytes(code[i:i+4],"little")<feature_base+len(code) for i in (12,16,20,24,28)):
            raise ValueError("feature extension entries")
        data=code.ljust((len(code)+31)//32*32,b"\xff")
        (out/"features.bin").write_bytes(data)
        lines=[flash.record(0,4,(feature_base>>16).to_bytes(2,"big"))]
        lines.extend(flash.record((feature_base&65535)+i,0,data[i:i+16]) for i in range(0,len(data),16))
        (out/"features.hex").write_text("\n".join(lines+[flash.record(0,1,b"")])+"\n",encoding="ascii")
        shutil.copyfile(stage/"features.elf",out/"features.elf")
        feature_hash=hashlib.sha256(data).hexdigest()
        for name in ("power_on","telemetry"):
            run("cc1","-quiet","-std=gnu11","-Os","-mcpu=tc26xx","-ffreestanding","-fno-common",
                "-fno-jump-tables","-msmall-data=1","-msmall-const=1","-DPOWER_ON_MONITOR=1",
                "-DDEBUG_IPS=1","-DROUTE_TRIAL=1","-o",name+".s",name+".c")
        for name,src in (("reset","route.S"),("setup","power_on.s"),("dash","telemetry.s")):
            run("tricore-elf-as","-mtc161","-o",name+".o",src)
        try:
            run("tricore-elf-ld","--mcpu=tc161","-Map=route.map","-T","route.ld","-o","run.elf","reset.o","setup.o","dash.o")
        except subprocess.CalledProcessError:
            print((stage/"route.map").read_text().split(".rw ")[-1][:1800]);raise
        run("tricore-elf-objcopy","-O","binary","run.elf","run.bin")
        dis=run("tricore-elf-objdump","-d","run.elf").decode("ascii").replace("\r","")
        early=dis.split("<route_reset_guard>:",1)[1].split("\n\n",1)[0]
        if re.search(r"\b(?:call|fcall|ret|svlcx|stlcx)\w*\b|%(?:a10|sp)\b",early) or "<route_memory_init>" not in early:
            raise RuntimeError("reset guard requires execution context before RAM initialization:\n"+early)
        raw=(stage/"run.bin").read_bytes()
        symbols=run("tricore-elf-objdump","-t","run.elf").decode("ascii")
        start=int(re.search(r"(?m)^([a-f0-9]+).* __stream\b",symbols)[1],16)-flash.BASE
        constants=int(re.search(r"(?m)^([a-f0-9]+).* __const_size\b",symbols)[1],16)
        split=start+constants
        stream=raw[start:split]+compressible_code(raw[split:])
        encoder=zlib.compressobj(9,zlib.DEFLATED,-15,9)
        compressed=encoder.compress(stream)+encoder.flush()
        if zlib.decompress(compressed,-15)!=stream:raise ValueError("DEFLATE round trip")
        # Execute the same tiny startup decoder on the host before publishing a HEX.
        (stage/"check_decode.c").write_text('''#define ROUTE_INFLATE_HOST
#include "../route/inflate.h"
#include <stdio.h>
int main(void){
    unsigned char packed[32768],raw[32768];
    FILE *f=fopen("compressed.bin","rb");
    if(!f)return 1;
    unsigned size=(unsigned)fread(packed,1,sizeof packed,f);fclose(f);
    if(!inflate_route(packed,size,raw,EXPECTED))return 2;
    restore_branches(raw+CONSTANTS,EXPECTED-CONSTANTS);
    f=fopen("decoded.bin","wb");
    if(!f)return 3;
    return fwrite(raw,1,EXPECTED,f)!=EXPECTED || fclose(f);
}''')
        (stage/"compressed.bin").write_bytes(compressed)
        subprocess.run(["gcc","-O2",f"-DEXPECTED={len(raw)-start}",f"-DCONSTANTS={constants}","check_decode.c","-o","check_decode.exe"],cwd=stage,check=True)
        subprocess.run([str(stage/"check_decode.exe")],cwd=stage,check=True)
        if (stage/"decoded.bin").read_bytes()!=raw[start:]:raise ValueError("target decoder disagrees with ELF")
        data=raw[:start]+len(compressed).to_bytes(2,"little")+compressed
        if len(data)>16384:raise ValueError(f"packed image {len(data)} exceeds S0 (prefix {start}, raw {len(raw)})")
        flash.write_hex(out/"route.hex",data)
        if flash.load_hex(out/"route.hex")!=data:raise ValueError("image readback")
        shutil.copyfile(stage/"run.elf",out/"route.elf")
        manifest=dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest(),DEBUG_IPS=1,
                      feature_base=feature_base,feature_sha256=feature_hash)
        (out/"route.json").write_text(json.dumps(manifest,indent=2));print(manifest)

if __name__=="__main__":build()
