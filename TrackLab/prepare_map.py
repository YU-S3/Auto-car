"""Register the supplied artwork to the lab's existing metric floor coordinates."""
import base64
import io
import json
import sys
from pathlib import Path
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent

def registered_photo(image):
    # Destination coordinates span the entire exterior, with a small margin.
    corners = [(326,166),(2926,148),(3006,1241),(184,1226)]
    dest = [(32,32),(1332,32),(1332,502),(32,502)]
    mat, b = [], []
    for (u,v),(x,y) in zip(dest,corners):
        mat.extend(([u,v,1,0,0,0,-x*u,-x*v],[0,0,0,u,v,1,-y*u,-y*v]))
        b.extend([x,y])
    warp = np.linalg.solve(mat,b)
    track = image.transform((1365,535),Image.Transform.PERSPECTIVE,warp,Image.Resampling.BILINEAR)
    # Replace the parked car and its wire with an adjacent straight-stripe patch.
    track.paste(track.crop((346,0,425,76)),(465,0))
    return track

def prepare(source, target):
    with Image.open(source) as original:
        image = original.convert("RGB")
    if image.size == (3966, 1586):
        # Input stripe centre pixels 205.5..3635.5 and 111.5..1419.5.
        # PIL crop coordinates refer to pixel edges, hence the half pixel.
        sx, sy = 3430/1300, 1308/470
        left, top = 206 - 32.5*sx, 112 - 32.5*sy
        # Include the full right battery plate and bottom symbols outside the loop.
        w, h = 1380, 550
        track = image.resize((w,h), Image.Resampling.LANCZOS,
                             box=(left,top,left+w*sx,top+h*sy))
        track.save(target, quality=98, subsampling=0)
    elif image.size == (3206,1280):
        registered_photo(image).save(target,quality=93)
    else:
        raise ValueError(f"Unsupported track source dimensions: {image.size}")

def write_luma(texture, target, variable="TRACK_LUMA"):
    with Image.open(texture) as im:
        data = io.BytesIO()
        im.convert("L").save(data, "PNG")
    uri = "data:image/png;base64," + base64.b64encode(data.getvalue()).decode("ascii")
    target.write_text("window."+variable+"=" + json.dumps(uri) + ";", encoding="ascii")

if __name__=="__main__":
    texture = HERE/"track.jpg"
    prepare(Path(sys.argv[1]) if len(sys.argv)>1 else HERE/"track-design.png", texture)
    (HERE/"output").mkdir(exist_ok=True)
    write_luma(texture, HERE/"output/floor-luma.js")

