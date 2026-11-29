"""Replay ground snapshots and vary the observed battery's placement, light and occlusion."""
from pathlib import Path
import csv
import json
import subprocess
import sys
import tempfile
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
TRIAL = HERE.parents[1] / "docs/diagnostics/route-trial"


def main(out):
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        def build(name):
            exe = Path(tmp) / (name+".exe")
            subprocess.run(["gcc", "-O2", HERE/(name+".c"), "-o", exe], check=True)
            return exe
        probe = build("test_features")
        controller = build("replay_aligned")
        reports = []
        for name, args in [("compact-turn", []), ("upper-fit", ["third-stop"]), ("aligned-line", ["second-stop"])]:
            source = TRIAL / ("ground-outer-lap-"+name+"-1-run1")
            fields = [Image.open(source/f"field-{i}.png").convert("L") for i in (1, 2)]
            payload = (source/"state.bin").read_bytes() + b"".join(im.tobytes() for im in fields)
            reports.append(subprocess.check_output([controller, *args], input=payload).decode().strip())
        with (TRIAL/"ground-outer-lap-compact-turn-1-run1/static-aligned/frames.csv").open() as f:
            rows = csv.DictReader(f)
            static = "".join(" ".join(r[key] for key in ("near_x","far_x","support"))+"\n" for r in rows)
        reports.append(subprocess.check_output([controller,"aligned"], input=static.encode()).decode().strip())
        for name in ("test_control","test_motion"):
            reports.append(subprocess.check_output([build(name)]).decode().strip())

        results = {}
        def check(label, a, b, expected):
            data = a.tobytes()+b.tobytes()
            row = list(map(int,subprocess.check_output([probe,"pair"],input=data).split()))
            if expected is None:
                assert row[0]==0,(label,row)
            else:
                assert row[0] in (8,9) and abs(row[3]-expected)<=2,(label,row,expected)
            results[label]=row
        def shift(im,dx,dy):
            return im.transform(im.size,Image.Transform.AFFINE,(1,0,-dx,0,1,-dy),fillcolor=60)
        a,b=fields
        for dx in (-6,0,6):
            for dy in (-8,0,8):
                check(f"translation {dx},{dy}",shift(a,dx,dy),shift(b,dx,dy),44+dx)
        check("adjacent fields shifted two columns",a,shift(b,2,0),45)
        check("lower illumination",a.point(lambda x:28+int(.65*x)),b.point(lambda x:28+int(.65*x)),44)
        def cut(im):
            copy=im.copy()
            ImageDraw.Draw(copy).rectangle((35,38,54,45),fill=63)
            return copy
        check("missing eight rows",cut(a),cut(b),44)
        check("inconsistent field directions",a,shift(b,12,0),None)
        check("blank field",a,Image.new("L",b.size,58),None)
        def parallel(im):
            copy=im.copy()
            ImageDraw.Draw(copy).rectangle((68,2,72,83),fill=245)
            return copy
        check("second parallel stripe",parallel(a),parallel(b),None)
    (out/"fit-tests.json").write_text(json.dumps(results,indent=2))
    (out/"controller-replay.txt").write_text("\n".join(reports)+"\n")
    print("\n".join(reports[:3]),"\n",len(results),"camera variants passed")


if __name__=="__main__":
    main(Path(sys.argv[1]))
