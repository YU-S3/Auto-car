"""Validate the exact embedded decoder and recognizer on the unmodified DMA bytes."""
import json
from pathlib import Path
import subprocess
import tempfile

workspace=Path(__file__).resolve().parents[2]
results={}
for dataset,kind in (("track-marks-20261124-153825","branch"),("route-corner-1","turn"),("route-diode-1","stop")):
    folder=workspace/"docs/diagnostics"/dataset
    meta=json.loads((folder/"capture.json").read_text());raw=(folder/"camera-stream.bin").read_bytes()
    rows=[]
    with tempfile.TemporaryDirectory() as temp:
        f=Path(temp)/"field.raw"
        for a,b in zip(meta["marks"],meta["marks"][1:]):
            if not meta["base"]<a<b<meta["end"]:continue
            f.write_bytes(raw[a-meta["base"]:b-meta["base"]])
            line=subprocess.check_output([workspace/"host/build/route-field.exe",f]).decode().strip()
            if line=="incomplete":continue
            valid,near,far,elbow,side,diode=map(int,line.split());rows.append(line)
            assert valid
            if kind=="branch":assert side>=0 and elbow<0 and diode<40
            if kind=="turn":assert elbow>=62 and diode<40
            if kind=="stop":assert diode>=40
    assert len(rows)>=4,(dataset,rows)
    results[dataset]=rows
print(json.dumps(results,indent=2))
(workspace/"docs/diagnostics/route-trial/replay.json").write_text(json.dumps(results,indent=2))
