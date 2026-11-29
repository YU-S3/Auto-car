"""PC-only comparison on the two saved VSYNC fields and the archived course scenes."""
import json
from collections import Counter
from pathlib import Path
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw, ImageFont, ImageOps
from replay_nodes import collect

HERE=Path(__file__).resolve().parent
DOCS=HERE.parents[1]/"docs/diagnostics"
GROUND=DOCS/"route-trial/ground-outer-lap-gap-smooth-1-run1"
Y=list(range(16,97,4))

def decode(row):
    valid,near,far,support,threshold,proof,*centres=map(int,row.split())
    assert len(centres)==len(Y)
    return dict(old_valid=valid,old_near=near,old_far=far,old_support=support,threshold=threshold,
                accepted=bool(proof),xy=[(x,y) for x,y in zip(centres,Y) if x>=0])

def agrees(a,b):
    x_by_y=dict((y,x) for x,y in a["xy"])
    common=[abs(x-x_by_y[y]) for x,y in b["xy"] if y in x_by_y]
    return a["accepted"] and b["accepted"] and len(common)>=19 and max(common)<=3

def main(out):
    out.mkdir(exist_ok=True,parents=True)
    a,b=[Image.open(GROUND/f"field-{i}.png").convert("L") for i in (1,2)]
    shots={"field-1":a,"field-2":b,"mirror":ImageOps.mirror(a)}
    for name,rect,val in (("no far stripe",(0,12,95,36),18),("no middle stripe",(0,42,95,65),18),
                          ("second long stripe",(65,6,68,117),250),("no near connection",(51,98,65,115),18),
                          ("horizontal branch",(0,73,60,79),250),("black",(0,0,95,119),0),("white",(0,0,95,119),255)):
        im=a.copy();ImageDraw.Draw(im).rectangle(rect,fill=val);shots[name]=im
    with tempfile.TemporaryDirectory() as temp:
        def build(name):
            exe=Path(temp)/(name+".exe")
            subprocess.run(["gcc","-std=c11","-O2","-Wall",HERE/(name+".c"),"-o",exe],check=True)
            return exe
        probe=build("replay_long_stem")
        def measure(images):
            rows=subprocess.check_output([probe],input=b"".join(im.tobytes() for im in images)).splitlines()
            return [decode(line) for line in rows]
        cases=dict(zip(shots,measure(shots.values()),strict=True))
        assert agrees(cases["field-1"],cases["field-2"])
        assert cases["mirror"]["accepted"] and not agrees(cases["field-1"],cases["mirror"])
        for name in list(shots)[3:]:
            assert not cases[name]["accepted"] and not agrees(cases["field-1"],cases[name]),(name,cases[name])
        samples=collect(build("node_probe"),DOCS)
        results=measure([im for *_,im in samples])
        matches=[(src,name,i) for (src,name,i,_),r in zip(samples,results,strict=True) if r["accepted"]]
        assert not any(src=="camera" and name in ("branch","turn") for src,name,_ in matches),matches
        totals=Counter(src+"/"+name for src,name,i,im in samples)
        pair_probe=build("test_features")
        stop_case=subprocess.check_output([pair_probe,"stop-sequence"],input=a.tobytes()+b.tobytes()).decode().strip()
        def pairs(items):
            raw=b"".join(a.tobytes()+b.tobytes() for a,b in items)
            rows=subprocess.check_output([pair_probe,"pair"],input=raw).splitlines()
            return [list(map(int,row.split())) for row in rows]
        pair_result=pairs([(a,b),(a,ImageOps.mirror(b))]+[(a,shots[name]) for name in list(shots)[3:]])
        assert pair_result[0][0:2]==[7,3] and all(r[0]==0 for r in pair_result[1:])
        # Verify the deployed fallback on adjacent views of the same scene.
        consecutive=[(src,name,i,im,next_im) for (src,name,i,im),(src2,name2,_,next_im)
                     in zip(samples,samples[1:]) if (src,name)==(src2,name2)]
        archive_pairs=pairs([(im,next_im) for _,_,_,im,next_im in consecutive])
        activations=[(src,name,i,r[0]) for (src,name,i,_,_),r in zip(consecutive,archive_pairs,strict=True) if r[0]]
        allowed={5:{"bottom capacitor","right battery"},
                 8:{"bottom capacitor","right battery","top diode","bottom diode","top resistor","left lamp","right lamp"}}
        # The left-edge junction is a straight-through waypoint on this lap.
        # A fitted recovery there must follow the mapped outer leg, not the arm.
        allowed[9]=allowed[8]|{"left junction"}
        for (_,name,_,_,_),row in zip(consecutive,archive_pairs,strict=True):
            if row[0]==9:
                assert row[1]==4 and abs(row[3]-48)<=5 and abs(row[2]-48)<=5,(name,row)
        assert all(src=="map" and name in allowed.get(proof,set()) for src,name,i,proof in activations),activations
    result=dict(stop_case=stop_case,firmware_pair=pair_result,archive_pair_count=len(consecutive),firmware_activations=activations,fields=cases,archive_fields=len(samples),scene_counts=totals,additional_geometry=matches)
    (out/"replay.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    # Measured points on the original image coordinates; keep the raw view beside them.
    zoom=3;w,h=a.width*zoom,a.height*zoom
    canvas=Image.new("RGB",(2*w+28,h+76),"#19232d")
    pen=ImageDraw.Draw(canvas)
    fonts=Path("C:/Windows/Fonts/msyh.ttc")
    font=ImageFont.truetype(str(fonts),16) if fonts.exists() else ImageFont.load_default()
    for j,label in enumerate(("停车原图","远处往近处追踪")):
        offset=8+(w+12)*j;top=32
        canvas.paste(a.resize((w,h),Image.Resampling.NEAREST),(offset,top))
        pen.text((offset,4),label,font=font,fill="white")
        if j:
            for x,y in cases["field-1"]["xy"]:
                cx,cy=offset+x*zoom+1,top+y*zoom+1
                pen.ellipse((cx-2,cy-2,cx+2,cy+2),fill="#19cf82")
    pen.text((8,h+40),"绿点为实测线中心；图案下端未画推测线。",font=font,fill="white")
    canvas.save(out/"far-to-near.png")
    print("Original fields:",[cases[f"field-{i}"]["xy"] for i in (1,2)])
    print("Archive fields:",len(samples),"additional matches:",matches)

if __name__=="__main__":main(Path(sys.argv[1]))
