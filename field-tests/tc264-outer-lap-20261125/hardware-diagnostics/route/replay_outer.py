"""Exercise the embedded detector on oriented crops of this lap's 3206×1280 overhead photo."""
import argparse
import csv
import math
from pathlib import Path
import subprocess
import tempfile

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
TL, BL, BR, TR = (325, 166), (185, 1225), (3002, 1251), (2925, 149)
EDGES = [(TR, TL), (TL, BL), (BL, BR), (BR, TR)]
LANDMARKS = [
    ("TL", 0, TL), ("BL", 1, BL), ("BR", 2, BR), ("TR", 3, TR),
    ("left lamp", 1, (202, 1018)), ("left junction", 1, (288, 450)),
    ("bottom capacitor", 2, (1440, 1242)), ("bottom branch", 2, (2228, 1244)),
    ("right switch", 3, (2961, 651)), ("top branch", 0, (1470, 165)),
    ("top diode", 0, (2000, 163)), ("right battery", 3, (2941, 301)),
    ("right lamp", 3, (2986, 1006)), ("bottom diode", 2, (2662, 1249)),
    ("top resistor", 0, (2698, 125)),
]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("photo", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    image = Image.open(args.photo).convert("L")
    if image.size != (3206, 1280):
        raise ValueError("expected the supplied 3206x1280 course photo")
    args.output.mkdir(parents=True, exist_ok=True)
    montage = Image.new("RGB", (5 * 108, 3 * 146))
    draw = ImageDraw.Draw(montage)
    fields = "valid near far elbow side diode threshold support corner".split()
    with tempfile.TemporaryDirectory() as tmp, (args.output / "map-views.csv").open("w", newline="") as f:
        exe = Path(tmp) / "route-view.exe"
        controller = Path(tmp) / "route-corner.exe"
        raw = Path(tmp) / "view.raw"
        subprocess.run(["gcc", "-O2", ROOT / "hardware-diagnostics/route/test_view.c", "-o", exe], check=True)
        subprocess.run(["gcc", "-O2", ROOT / "hardware-diagnostics/route/test_corner.c", "-o", controller], check=True)
        writer = csv.writer(f)
        writer.writerow(["feature", "feature_row", *fields])
        for idx, (name, edge, (x, y)) in enumerate(LANDMARKS):
            (x0, y0), (x1, y1) = EDGES[edge]
            length = math.hypot(x1-x0, y1-y0)
            fx, fy = (x1-x0)/length, (y1-y0)/length
            rx, ry = -fy, fx
            decisions = []
            sequence = bytearray()
            for row in range(36, 117, 8):
                transform = (2*rx, -2*fx, x-96*rx+2*row*fx,
                             2*ry, -2*fy, y-96*ry+2*row*fy)
                crop = image.transform((96, 120), Image.Transform.AFFINE, transform, Image.Resampling.BILINEAR)
                raw.write_bytes(crop.tobytes())
                sequence.extend(crop.tobytes())
                values = list(map(int, subprocess.check_output([exe, raw]).split()))
                writer.writerow([name, row, *values])
                decisions.append(bool(values[-1]))
                if row == 76:
                    xx, yy = idx % 5 * 108, idx // 5 * 146
                    montage.paste(crop, (xx, yy))
                    draw.text((xx, yy+121), name, fill="white")
            raw.write_bytes(sequence)
            approach, fault = map(int, subprocess.check_output([controller, "sweep", raw]).split())
            first, first_fault = map(int, subprocess.check_output([controller, "first-sweep", raw]).split())
            print(name, "corner decisions", "".join("1" if v else "." for v in decisions),
                  "approach field", approach, "fault", fault, "first-leg field", first, "fault", first_fault)
            assert (first>=0)==(idx<4), name
            assert (approach>=0)==(idx<4), name
            if idx < 4:
                assert any(a and b for a, b in zip(decisions, decisions[1:])), name
            else:
                assert not any(decisions), name
    montage.save(args.output / "map-views.png")


if __name__ == "__main__":
    main()
