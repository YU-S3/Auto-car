"""PC field-camera brightness, a measured bright patch, and the fan-only gyro signal."""
import hashlib
import math

import numpy as np
from PIL import Image

from field_conditions import DIAG


ROUTE = DIAG / "route-trial"
LIGHT_TRIALS = ("aligned-line", "compact-turn", "continuity", "measured-guide", "upper-fit", "upper-guide")
GLARE = ROUTE / "ground-outer-lap-gap-smooth-1-run1/field-2.png"


def source(name):
    return ROUTE / f"ground-outer-lap-{name}-1-run1/field-2.png"


def photo(path):
    with Image.open(path) as image:
        if image.size != (96,120) or image.mode != "L":
            raise ValueError(f"Unexpected camera field {path}")
        return np.asarray(image).astype(float)


def shade_grid(a):
    # Ignore the bright printed artwork. Fill white-dominated 12px tiles from
    # nearby blue floor, then smooth beyond a normal stripe width.
    tiles=a.reshape(10,12,8,12).transpose(0,2,1,3).reshape(80,-1)
    floor=tiles<160
    good=floor.sum(axis=1)>=50
    values=np.array([np.median(t[m]) for t,m in zip(tiles[good],floor[good])])
    cells=np.indices((10,8)).reshape(2,-1).T
    weights=np.exp(-.5*((cells[:,None,:]-cells[good])**2).sum(axis=2)/1.1**2)
    return ((weights@values)/weights.sum(axis=1)).reshape(10,8)


def full_shade(grid):
    return np.asarray(Image.fromarray(grid.astype("float32")).resize((96,120),Image.Resampling.BILINEAR))


def field_sensor_profile(seed, mode):
    lighting_rng, gyro_rng=[np.random.default_rng(s) for s in np.random.SeedSequence([seed,3]).spawn(2)]
    path=source(str(lighting_rng.choice(LIGHT_TRIALS)))
    donor=str(gyro_rng.choice(["35-24-run1","35-40-run1"]))
    motion=DIAG/("ground-single-corner-"+donor)/"motion.csv"
    a=np.genfromtxt(motion,delimiter=",",names=True)
    first_drive=np.flatnonzero((a["pwm_left_permille"]!=0)|(a["pwm_right_permille"]!=0))[0]
    ramp=a[:first_drive]
    ramp=ramp[ramp["fan_permille"]>0]
    meta=dict(profile=mode,shade_source=str(path.relative_to(DIAG)),shade_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
              shade_grid=shade_grid(photo(path)).round(4).tolist(),
              ramp_source=donor,ramp_sha256=hashlib.sha256(motion.read_bytes()).hexdigest(),
              ramp_ms=(ramp["ms"]-ramp["ms"][0]).round(4).tolist(),ramp_dps=(ramp["yaw_cdps"]*.01).tolist())
    if mode=="field-glare":
        meta.update(glare_source=str(GLARE.relative_to(DIAG)),glare_sha256=hashlib.sha256(GLARE.read_bytes()).hexdigest(),
                    glare_peak_ground_m=[.72,0.],glare_reference_heading_rad=math.pi)
    return meta


class FieldLight:
    def __init__(self,profile,fwd,side):
        self.shade=full_shade(np.array(profile["shade_grid"]))
        self.fwd=fwd[:,0]
        self.side0=side[:,0]
        self.side_pitch=side[:,1]-side[:,0]
        self.patch=None
        if "glare_source" in profile:
            path=DIAG/profile["glare_source"]
            if hashlib.sha256(path.read_bytes()).hexdigest()!=profile["glare_sha256"]:
                raise ValueError("Glare reference does not match the archived field")
            image=photo(path)
            # Blank blue floor to the left of the hotspot supplies its local base.
            # The ROI is clear of the vertical stripe and the lower printed symbol.
            offset=np.median(image[:72,64:70],axis=1)
            patch=np.maximum(0,image[:72,70:]-offset[:,None])
            small=Image.fromarray(patch.astype("float32")).resize((13,24),Image.Resampling.BOX)
            patch=np.asarray(small.resize((26,72),Image.Resampling.BILINEAR))
            yy,xx=np.indices(patch.shape)
            window=np.clip(np.minimum.reduce((yy+1,72-yy,xx+1,26-xx))/4,0,1)
            self.patch=np.zeros_like(image)
            self.patch[:72,70:]=patch*window
            row,col=np.unravel_index(np.argmax(self.patch),self.patch.shape)
            self.heading=profile["glare_reference_heading_rad"]
            co,si=math.cos(self.heading),math.sin(self.heading)
            peak_x,peak_y=profile["glare_peak_ground_m"]
            self.origin=(peak_x-co*fwd[row,col]+si*side[row,col],peak_y-si*fwd[row,col]-co*side[row,col])

    def apply(self,im,world_x,world_y):
        # 25 and 255 are the blue floor and white ink of the measured geometry map.
        ink=np.clip((im.astype(float)-25)/230,0,1)
        light=self.shade
        if self.patch is not None:
            dx=world_x-self.origin[0]
            dy=world_y-self.origin[1]
            co,si=math.cos(self.heading),math.sin(self.heading)
            f=dx*co+dy*si
            s=-dx*si+dy*co
            row=np.interp(f,self.fwd[::-1],np.arange(119,-1,-1),left=-1,right=-1)
            base=np.interp(row,np.arange(120),self.side0)
            pitch=np.interp(row,np.arange(120),self.side_pitch)
            col=(s-base)/pitch
            inside=(row>=0)&(col>=0)&(col<95)&(row<119)
            rr=row[inside].astype(int);cc=col[inside].astype(int)
            fr=row[inside]-rr;fc=col[inside]-cc
            p=self.patch
            light=light.copy()
            light[inside]+=(1-fr)*((1-fc)*p[rr,cc]+fc*p[rr,cc+1])+fr*((1-fc)*p[rr+1,cc]+fc*p[rr+1,cc+1])
        return np.rint(np.clip(light+(255-self.shade)*ink,0,255)).astype(np.uint8)
