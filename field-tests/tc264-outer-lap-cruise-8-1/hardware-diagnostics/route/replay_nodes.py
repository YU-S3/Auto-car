"""Compare three thresholds and a four-edge junction probe on archived car fields and map crops."""
import argparse
import csv
import json
import math
import subprocess
import tempfile
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from replay_outer import EDGES, LANDMARKS

HERE = Path(__file__).resolve().parent
MODES = ("board", "otsu", "three_otsu")
FIELDS = "valid near far elbow side diode support threshold ports x y".split()
PORT_NAMES = {0:"?", 3:"DL", 7:"DLU", 9:"DR", 11:"DLR", 13:"DUR", 15:"DLUR"}


def otsu(image):
    # Use the first maximizing split, with the bright class strictly above it.
    counts = np.bincount(image[:, 4:-4].ravel(), minlength=256)
    n = counts.sum()
    w = np.cumsum(counts)
    sums = np.cumsum(counts * np.arange(256))
    ok = (w > 0) & (w < n)
    if not ok.any():
        return 256
    score = np.full(256, -1.0)
    delta = (sums[-1] * w[ok] - sums[ok] * n).astype(np.float64)
    score[ok] = delta**2 / (w[ok] * (n-w[ok]))
    return int(score.argmax()+1)


def prepare(image, mode):
    if mode == "board":
        return image
    parts = np.vsplit(image, 3) if mode == "three_otsu" else [image]
    return np.vstack([np.where(part >= otsu(part), 255, 0).astype("uint8") for part in parts])


def collect(exe, docs):
    samples = []
    for directory, kind in [("track-marks-20261124-153825","branch"),
                            ("route-corner-1","turn"),("route-diode-1","diode")]:
        folder = docs/directory
        meta = json.loads((folder/"capture.json").read_text(encoding="utf-8"))
        data = (folder/"camera-stream.bin").read_bytes()
        for i,(a,b) in enumerate(zip(meta["marks"],meta["marks"][1:])):
            if meta["base"] < a < b < meta["end"]:
                pixels = subprocess.check_output([exe,"decode"],input=data[a-meta["base"]:b-meta["base"]])
                if pixels:
                    samples.append(("camera",kind,i,np.frombuffer(pixels,np.uint8).reshape(120,96)))
    trial = docs/"route-trial"
    for version,label in [("exit-1","late_first"),("1","late_second"),("arc-1","exit_second")]:
        image = Image.open(trial/f"ground-outer-lap-8-{version}-run1"/"analysis-frame.png").convert("L")
        if image.size != (96,120):
            raise ValueError(f"unexpected stop image size {image.size}")
        samples.append(("stop",label,0,np.asarray(image)))
    photo = Image.open(trial/"outer-lap-8-1"/"course.jpg").convert("L")
    if photo.size != (3206,1280):
        raise ValueError("map dimensions differ from annotated coordinates")
    for name,edge,(x,y) in LANDMARKS:
        (x0,y0),(x1,y1) = EDGES[edge]
        length = math.hypot(x1-x0,y1-y0)
        fx,fy = (x1-x0)/length,(y1-y0)/length
        rx,ry = -fy,fx
        for row in range(36,117,8):
            tr=(2*rx,-2*fx,x-96*rx+2*row*fx,2*ry,-2*fy,y-96*ry+2*row*fy)
            image=photo.transform((96,120),Image.Transform.AFFINE,tr,Image.Resampling.BILINEAR)
            samples.append(("map",name,row,np.asarray(image)))
    return samples


def matches(kind,v):
    if kind=="branch":
        return v["valid"]>0 and v["side"]>=0 and v["elbow"]<0 and v["diode"]<40
    if kind=="turn":
        return v["valid"]>0 and v["elbow"]>=62 and v["diode"]<40
    return v["valid"]>0 and v["diode"]>=40


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output",type=Path)
    ap.add_argument("--diagnostics",type=Path,default=HERE.parents[1]/"docs/diagnostics")
    ap.add_argument("--fixtures",type=Path,help="Replay decoded fields and map crops from an NPZ bundle")
    ap.add_argument("--save-fixtures",type=Path,help="Export only 96x120 pixels and their scene labels")
    args=ap.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        exe=Path(tmp)/"node-probe.exe"
        subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-O2",HERE/"node_probe.c","-o",exe],check=True)
        if args.fixtures:
            with np.load(args.fixtures,allow_pickle=False) as bundle:
                samples=list(zip(bundle["source"].tolist(),bundle["scene"].tolist(),
                                 bundle["index"].tolist(),bundle["images"]))
        else:
            samples=collect(exe,args.diagnostics)
        if args.save_fixtures:
            src,scene,index,images=zip(*samples)
            np.savez_compressed(args.save_fixtures,source=src,scene=scene,index=index,images=np.stack(images))
        records=[]
        montage=Image.new("RGB",(3*240,3*270),"white")
        draw=ImageDraw.Draw(montage)
        for m,mode in enumerate(MODES):
            images=[prepare(image,mode) for _,_,_,image in samples]
            result=subprocess.check_output([exe],input=b"".join(i.tobytes() for i in images)).decode().splitlines()
            if len(result)!=len(samples):
                raise ValueError("short probe output")
            summary=defaultdict(Counter)
            for i,((src,name,index,image),line) in enumerate(zip(samples,result)):
                v=dict(zip(FIELDS,map(int,line.split())))
                # A second opinion for the approach state only. The MCU's existing
                # eligibility, motion and consecutive-field checks still need replay.
                v["left_candidate"]=int(v["ports"]==3 and 62<=v["y"]<=96 and
                                        v["valid"]==1 and v["diode"]<0 and
                                        abs(v["side"]-v["y"])<=6)
                records.append(dict(source=src,scene=name,field=index,mode=mode,**v))
                port=PORT_NAMES[v["ports"]]
                if src=="camera":
                    summary[name][port]+=1
                    summary[name]["accepted"]+=int(matches(name,v))
                    if name not in [s[1] for s in samples[:i] if s[0]=="camera"]:
                        col=("branch","turn","diode").index(name)
                        xx,yy=col*240,m*270
                        vis=Image.fromarray(np.where(images[i]>=v["threshold"],255,0).astype("uint8")).convert("RGB")
                        if v["ports"]:
                            x,y=v["x"],v["y"]
                            ImageDraw.Draw(vis).rectangle((x-19,y-13,x+19,y+13),outline="lime")
                        montage.paste(vis.resize((192,240),Image.Resampling.NEAREST),(xx,yy))
                        draw.text((xx,yy+242),f"{name} / {mode} / {port}",fill="black")
            print(mode,json.dumps(summary))
        montage.save(args.output/"camera-boxes.png")
        with (args.output/"fields.csv").open("w",newline="",encoding="utf-8") as f:
            writer=csv.DictWriter(f,fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
        results={}
        for mode in MODES:
            same=[r for r in records if r["mode"]==mode]
            summary={}
            for source,name,_,_ in samples:
                if name in summary:
                    continue
                rows=[r for r in same if r["scene"]==name and r["source"]==source]
                summary[name]=dict(source=source,n=len(rows),ports=dict(Counter(PORT_NAMES[r["ports"]] for r in rows)),
                                   left_rows=[r["field"] for r in rows if r["ports"]==3],
                                   candidate_fields=[r["field"] for r in rows if r["left_candidate"]])
                if source=="camera":
                    summary[name]["accepted"]=sum(matches(name,r) for r in rows)
            results[mode]=summary
        (args.output/"summary.json").write_text(json.dumps(results,indent=2),encoding="utf-8")


if __name__=="__main__":
    main()
