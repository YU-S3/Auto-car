"""Run the real C recovery and target limiter against the last drive and controlled tape gaps."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from PIL import Image, ImageDraw, ImageOps
from replay_nodes import collect

HERE=Path(__file__).resolve().parent
DOCS=HERE.parents[1]/"docs/diagnostics"
GROUND=DOCS/"route-trial/ground-outer-lap-8-far-guide-1-read1"

def main(out):
    out.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        def build(name):
            exe=Path(tmp)/(name+".exe")
            subprocess.run(["gcc","-O2",HERE/(name+".c"),"-o",exe],check=True)
            return exe
        probe=build("test_gap")
        def check(im,prior=(48,48),leaving=False):
            args=[probe,*map(str,prior)]+(["leaving"] if leaving else [])
            return list(map(int,subprocess.check_output(args,input=im.tobytes()).split()))
        a,b=[Image.open(GROUND/f"field-{i}.png").convert("L") for i in (1,2)]
        cases={}
        for label,im,prior,expected in (("last real field",a,(75,78),4),("next real field",b,(75,78),4),
                         ("mirror",ImageOps.mirror(a),(20,17),4),("wrong history",a,(21,18),0)):
            cases[label]=check(im,prior)
            assert cases[label][0]==expected,(label,cases[label])
        stripe=Image.new("L",(96,120),30)
        ImageDraw.Draw(stripe).rectangle((44,0,51,119),fill=215)
        gallery=[]
        for low,high,want in ((52,56,5),(48,60,5),(42,68,5),(62,94,5),(42,96,0),(65,120,0),(0,120,0)):
            im=stripe.copy();im.paste(30,(0,low,96,high));name=f"gap rows {low}..{high-1}"
            cases[name]=check(im);assert cases[name][0]==want,(name,cases[name])
            gallery.append((name,im))
        for label in ("parallel","lateral jump","no far stem","all white"):
            im=stripe.copy();im.paste(30,(0,46,96,66))
            if label=="parallel":ImageDraw.Draw(im).rectangle((54,0,58,119),fill=215)
            elif label=="lateral jump":im.paste(30,(0,0,96,46));ImageDraw.Draw(im).rectangle((59,0,65,45),fill=215)
            elif label=="no far stem":im.paste(30,(0,0,96,60))
            else:im.paste(215,(0,0,96,120))
            cases[label]=check(im);assert cases[label][0]==0,(label,cases[label])
        samples=collect(build("node_probe"),DOCS)
        hits={}
        for src,name,i,im in samples:
            hit=check(im)
            if hit[0]:hits.setdefault(src+"/"+name,[]).append(i)
            if name in ("turn","branch","late_first","late_second","TL","TR","BL","BR"):
                assert hit[0]==0,(src,name,i,hit)
            if src=="map" and name=="bottom capacitor" and i in (84,108,116):
                cases[f"capacitor {i}"]=check(im,(45,50),i!=84)
                assert cases[f"capacitor {i}"][0]==(5 if i==84 else 6)
        plate=Image.new("L",(96*4,140*2),32);draw=ImageDraw.Draw(plate)
        for i,(title,img) in enumerate(gallery):
            x,y=i%4*96,i//4*140;plate.paste(img,(x,y));draw.text((x+2,y+120),title,fill=240)
        plate.save(out/"tape-gaps.png")
        with (GROUND/"motion.csv").open() as f:rows=[{k:int(v) for k,v in r.items()} for r in csv.DictReader(f)]
        start=len(rows)-2
        while start and rows[start-1]["phase"]==1:start-=1
        rows=rows[start:];base=rows[0]["stm"];index=0;inputs=[];points=[]
        for ms in range(0,((rows[-1]["stm"]-base)&0xffffffff)//50000+6,5):
            while index+1<len(rows) and ((rows[index+1]["stm"]-base)&0xffffffff)<=ms*50000:index+=1
            r=rows[index];gl,gr=r["goal_l_mrps"],r["goal_r_mrps"]
            inputs.append([gl,gr,r["yaw_cdps"],int(r["support"]>=35),r["near_x"],r["far_x"],r["support"],5])
            points.append([ms,gl,gr])
        response=subprocess.check_output([probe,"speed"],input="".join(" ".join(map(str,v))+"\n" for v in inputs).encode())
        last=(0,0);max_up=max_down=0
        with (out/"speed-replay.csv").open("w",newline="") as f:
            w=csv.writer(f);w.writerow(["ms","old_left","old_right","limited_left","limited_right","settle_ms"])
            for point,line in zip(points,response.splitlines(),strict=True):
                left,right,hold=map(int,line.split());w.writerow([*point,left,right,hold])
                if any(point[1:]):
                    for old,new in zip(last,[left,right]):
                        assert -80<=new-old<=30
                        max_up=max(max_up,new-old);max_down=max(max_down,old-new)
                else:assert left==right==0
                last=(left,right)
        assert last==(0,0) and max_up>0 and max_down>0
        result=dict(cases=cases,samples=len(samples),unprimed_recovery=hits,
                    replay_ticks=len(points),max_up_mrps_per_5ms=max_up,max_down_mrps_per_5ms=max_down)
        (out/"gap-results.json").write_text(json.dumps(result,indent=2))
        print(result)

if __name__=="__main__":main(Path(sys.argv[1]))
