"""Repeat the full PC gate for the outer-lap contour firmware. No target I/O."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from collections import Counter, defaultdict
from PIL import Image, ImageDraw
from replay_nodes import collect

HERE=Path(__file__).resolve().parent
DOCS=HERE.parents[1]/"docs/diagnostics"
TRIAL=DOCS/"route-trial"
ICONS="none lamp diode capacitor battery switch resistor unknown".split()

def main(out):
    out.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory() as temp:
        temp=Path(temp)
        def compile(name):
            exe=temp/(name+".exe")
            subprocess.run(["gcc","-std=c11","-O2",HERE/(name+".c"),"-o",exe],check=True)
            return exe
        feature=compile("test_features");corner=compile("test_corner")
        log=[]
        def run(cmd,data=None):
            r=subprocess.run(cmd,input=data,check=True,stdout=subprocess.PIPE)
            return r.stdout.decode().strip()
        for name in ("test_components","test_control","test_motion"):
            log.append(run([compile(name)]))
        latest=TRIAL/"ground-outer-lap-continuity-1-run1"
        log.append(run([feature,"upper-stop"],b"".join(
            Image.open(latest/f"field-{i}.png").convert("L").tobytes() for i in (1,2))))
        current=TRIAL/"ground-outer-lap-8-tight-arc-1-run1/analysis-frame.png"
        pixels=Image.open(current).convert("L")
        log.append(run([feature,"exit"],pixels.tobytes()))
        for mode,folder in [("printed-exit","far-exit-1-run1"),("far-crossing","components-1-run2"),
                            ("exit","arc-1-run1"),("stop","1-run1"),("first-entry","exit-1-run1")]:
            path=TRIAL/("ground-outer-lap-8-"+folder)
            raw=temp/"archive.raw"
            raw.write_bytes(Image.open(path/"analysis-frame.png").convert("L").tobytes())
            args=[corner,mode,raw]
            if mode=="first-entry":args.append(path/"decisions.csv")
            log.append(run(args))
        samples=collect(compile("node_probe"),DOCS)
        batch=b"".join(im.tobytes() for *_,im in samples)
        output=run([feature],batch).splitlines();assert len(output)==len(samples)
        scores=defaultdict(Counter)
        with (out/"icon-replay.csv").open("w",newline="") as f:
            w=csv.writer(f);w.writerow("source scene index icon paired near_x far_x support".split())
            for (src,name,i,im),row in zip(samples,output):
                kind,paired,n,f,s=map(int,row.split());label=ICONS[kind]
                scores[src+"/"+name][label]+=1;w.writerow([src,name,i,label,paired,n,f,s])
        assert scores["camera/diode"]["diode"]==6 and scores["camera/branch"]["none"]==7
        assert scores["camera/turn"]["none"]==5
        for scene,label in [("left lamp","lamp"),("right lamp","lamp"),("bottom capacitor","capacitor"),
                ("right switch","switch"),("right battery","battery"),("top diode","diode"),("top resistor","resistor")]:
            assert scores["map/"+scene][label]>=3,scene
        (out/"icon-results.json").write_text(json.dumps(scores,indent=2))
        stopped=TRIAL/"ground-outer-lap-8-contour-1-run1"
        captures=(stopped/"last-capture.bin").read_bytes()
        marks=json.loads((stopped/"telemetry.json").read_text())[0]["marks"]
        fields=[]
        for i in (1,2):
            a,b=marks[i:i+2]
            assert marks[0]<a<b<marks[0]+len(captures)
            decoded=subprocess.check_output([temp/"node_probe.exe","decode"],input=captures[a-marks[0]:b-marks[0]])
            assert decoded==Image.open(stopped/f"capture-field-{i}.png").tobytes()
            fields.append(decoded)
        assert fields[0]==Image.open(stopped/"analysis-frame.png").tobytes() and fields[0]!=fields[1]
        log.append(run([feature,"third"],b"".join(fields)))
        panels=Image.new("RGB",(3*288,415),"#131722")
        labels=("Stop / previous guide","Same field / new guide","Next VSYNC / new guide")
        for panel,(data,cmd) in enumerate(((fields[0],[feature]),(fields[0],[feature,"far"]),(fields[1],[feature,"far"]))):
            _,_,near,far,_=map(int,run(cmd,data).split())
            im=Image.frombytes("L",(96,120),data).resize((288,360),Image.Resampling.NEAREST).convert("RGB")
            p=ImageDraw.Draw(im)
            # Mark the estimated lateral positions on representative rows of
            # their respective measuring bands. Preserve the original pixels.
            for x,y,c in ((near,97,"#ffac40"),(far,60 if not panel else 16,"#36e5ff")):
                u,v=x*3+1,y*3+1
                p.ellipse((u-6,v-6,u+6,v+6),outline=c,width=2)
            panels.paste(im,(panel*288,28))
            p=ImageDraw.Draw(panels)
            p.text((8+panel*288,6),labels[panel],fill="white")
            p.text((8+panel*288,394),f"near x={near}    far x={far}",fill="white")
        panels.save(out/"third-turn-far-guide.png")
        enhanced=run([feature,"far"],batch).splitlines()
        hits=Counter()
        for (src,name,i,im),line,old in zip(samples,enhanced,output):
            if line==old:continue
            assert line.split()[1]=="2" and src=="map" and name in ("left lamp","right lamp"),(src,name,i,line)
            hits[name]+=1
        assert set(hits)=={"left lamp","right lamp"}
        log.append(f"archived camera/stop/map regression: {len(samples)} fields, new geometry only on {dict(hits)}")
        field=Image.frombytes("L",(96,120),fields[0])
        cuts={}
        for name,rect in [("upper removed",(0,0,96,34)),("near removed",(0,54,96,120)),
                          ("severed stem",(0,33,96,46)),("one flank",(16,63,42,119))]:
            ablated=field.copy();ablated.paste(0,rect);cuts[name]=ablated
        parallel=Image.new("L",(96,120));pen=ImageDraw.Draw(parallel)
        for x in (32,66):pen.rectangle((x,0,x+3,119),fill=255)
        cuts["two parallel lines"]=parallel
        for name,im in cuts.items():
            result=run([feature,"far"],im.tobytes()).split()
            assert result[1]!="2",(name,result)
        log.append("rejected object guide: "+", ".join(cuts))
        log.append(run([sys.executable,HERE/"replay_outer.py",TRIAL/"outer-lap-8-1/course.jpg",out]))
        (out/"pc-results.txt").write_text("\n".join(log)+"\n",encoding="utf-8")
        print("\n".join(log))
        # Draw the measured edges accepted in the new exit bands.
        draw_img=pixels.convert("RGB");draw=ImageDraw.Draw(draw_img)
        for y in range(48,110):
            pts=[x for x in range(96) if pixels.getpixel((x,y))>=160]
            if pts:
                draw.point((min(pts),y),fill="lime");draw.point((max(pts),y),fill="cyan")
        draw.line((48,48,48,109),fill="red")
        draw_img.resize((384,480),Image.Resampling.NEAREST).save(out/"last-field-edges.png")

if __name__=="__main__":main(Path(sys.argv[1]))

