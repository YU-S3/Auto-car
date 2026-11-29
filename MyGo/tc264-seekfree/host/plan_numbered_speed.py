"""Generate the distance-indexed wheel-speed envelope for the surveyed 1-24 route.

The LP enforces independent forward drive/coast limits of both wheels. All
coordinates and targets are compiled as constants; no solver runs on the MCU.
"""
import argparse
import math
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from scipy.sparse import coo_matrix

CONTROL = Path(__file__).resolve().parents[1] / 'control'
PROFILES = {
    # Tangent distance, lateral acceleration, nominal drive fraction, coast
    # margin, bend speed ceiling, straight and individual wheel ceilings.
    'balanced40': (.185,10.,.66,1.05,2.2,40.,48.),
    'sprint40': (.190,24.,.66,1.,3.5,40.,48.),
    'probe50': (.194,30.,.66,1.,3.5,50.,65.),
}
def generate(radius, lateral, traction, coast, corner_limit, straight_limit, destination, wheel_limit=48.):
    if not (0<radius and 0<lateral and .084<traction<=.75 and coast>0 and
            corner_limit>0 and 0<straight_limit<=wheel_limit):
        raise ValueError('Invalid geometry, speed or actuator limits')
    vertices=(np.array([(495,37),(32,32),(34,502),(319,502),(285,254),(614,250),
                       (614,147),(157,156),(173,428),(456,425),(428,249),(614,250),
                       (618,505),(787,505),(785,325),(921,324),(911,180),(1190,177),
                       (1178,328),(981,324),(992,506),(1333,505),(1332,32),(495,37)],float)-32)*.004
    if 2*radius>=min(np.linalg.norm(np.diff(vertices,axis=0),axis=1)):
        raise ValueError('Neighbouring rounded corners overlap')
    # Euler bends with linear curvature ramps at the ends and constant curvature in the middle.
    points=[vertices[0]]; headings=[]; curvatures=[]; corners=[]; directions=[]
    def append(p,h,k,c,d):
        points.append(p);headings.append(h);curvatures.append(k);corners.append(c);directions.append(d)
    for i in range(1,len(vertices)):
        incoming=vertices[i]-vertices[i-1]
        h=math.atan2(incoming[1],incoming[0])
        if i==1:headings.append(h);curvatures.append(0.);corners.append(0);directions.append(0)
        if i<len(vertices)-1:
            outgoing=vertices[i+1]-vertices[i]
            angle=math.remainder(math.atan2(outgoing[1],outgoing[0])-h,math.tau)
            t=np.linspace(0,1,65)
            ramp=.22
            weight=np.minimum(1,np.minimum(t,1-t)/ramp)
            angle_f=np.r_[0,np.cumsum((weight[1:]+weight[:-1])/2*np.diff(t))]
            angle_f=angle_f/angle_f[-1]*angle
            xy=np.column_stack([np.cos(h+angle_f),np.sin(h+angle_f)])
            arc_xy=np.vstack([[0,0],np.cumsum((xy[1:]+xy[:-1])/2*np.diff(t)[:,None],axis=0)])
            chord=radius*(incoming/np.linalg.norm(incoming)+outgoing/np.linalg.norm(outgoing))
            arclen=np.linalg.norm(chord)/np.linalg.norm(arc_xy[-1])
            end=vertices[i]-radius*incoming/np.linalg.norm(incoming)
        else:end=vertices[i]
        start=points[-1]; count=math.ceil(np.linalg.norm(end-start)/.012)
        for j in range(1,count+1):
            append(start+(end-start)*j/count,h,0.,i-1,0)
        if i<len(vertices)-1:
            sign=1 if angle<0 else -1
            directions[-1]=sign
            for j in range(2,len(t),2):
                last=j==len(t)-1
                append(end+arc_xy[j]*arclen,h+angle_f[j],-weight[j]*angle/(arclen*(1-ramp)),i if last else i-1,0 if last else sign)
    pos=np.array(points); distances=np.linalg.norm(np.diff(pos,axis=0),axis=1)
    station=np.r_[0,np.cumsum(distances)]
    k=np.array(curvatures); n=len(k); wheel=np.column_stack((1-.071*k,1+.071*k))
    if wheel.min()<=0:raise ValueError('This radius needs reverse drive')
    limit=np.minimum(straight_limit*np.pi*.023,wheel_limit*np.pi*.023/wheel.max(axis=1))
    limit=np.minimum(limit,np.sqrt(lateral/np.maximum(np.abs(k),.001)))
    limit=np.where(np.abs(k)>.001,np.minimum(limit,corner_limit),limit)
    v=np.minimum(limit,np.ones(n)); v[0]=0;v[-1]=.08
    # Each iteration tightens segment time from the preceding speed solution.
    for it in range(28):
        dt=2*distances/np.maximum(.05,v[:-1]+v[1:])
        rows=[];cols=[];values=[];rhs=[]
        for side in (0,1):
            pivot=np.array(directions[:-1])!=0
            tau=np.where(pivot,(.12,.11)[side],(.23,.21)[side])
            gain=np.where(pivot,(240,146.44)[side],(234.32,212.02)[side])
            dead=np.where(pivot,(.084,.051)[side],.051)
            decay=np.exp(-dt/(tau*coast))
            power_decay=np.exp(-dt/tau)
            power_speed=(traction-dead)*gain*.023*np.pi*.96
            for first,second,bound in ((decay*wheel[:-1,side],-wheel[1:,side],np.zeros(n-1)),
                    (-power_decay*wheel[:-1,side],wheel[1:,side],(1-power_decay)*power_speed)):
                r=np.arange(len(rhs),len(rhs)+n-1)
                rows.extend(np.r_[r,r]);cols.extend(np.r_[np.arange(n-1),np.arange(1,n)])
                values.extend(np.r_[first,second]);rhs.extend(bound)
        bounds=np.column_stack((np.zeros(n),limit));bounds[0]=[0,0];bounds[-1]=[.08,.08]
        solution=linprog(-np.r_[distances,distances[-1]],A_ub=coo_matrix((values,(rows,cols)),shape=(len(rhs),n)).tocsr(),
                         b_ub=rhs,bounds=bounds,method='highs')
        if not solution.success:raise RuntimeError(solution.message)
        change=max(abs(v-solution.x));v=.55*solution.x+.45*v
        if change<.0003:break
    # Keep physical quantities in flash as fixed-point millimetres and milliradians.
    arr=np.column_stack((station*1000,pos*1000,np.unwrap(headings)*1000,k*1000,v*1000,corners,directions))
    scaled=np.rint(arr).astype(int)
    assert np.all(np.diff(scaled[:,0])>0)
    assert np.all(scaled[:,0]>=0) and max(scaled[:,0])<=65535
    assert np.max(np.abs(scaled[:,1:6]))<=32767
    assert np.all(np.any(np.diff(scaled[:,1:3],axis=0)!=0, axis=1))
    with destination.open('w',encoding='ascii',newline='\n') as stream:
        stream.write('/* Generated by host/plan_numbered_speed.py, SI quantities scaled by 1000. */\n')
        stream.write(f'enum {{ NUMBERED_WHEEL_LIMIT_MRPS = {round(wheel_limit*1000)}, COURSE_LATERAL_MM_S2 = {round(lateral*1000)} }};\nstatic const Knot path[] = {{\n')
        for row in scaled:
            stream.write('    {'+', '.join(map(str,row))+'},\n')
        stream.write('};\n')
    print('profile',n,'stations, reference seconds',round(sum(2*distances/(v[:-1]+v[1:])),3))
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key,default in zip(('radius','lateral','traction','coast','corner-limit','straight-limit','wheel-limit'),PROFILES['balanced40']):
        p.add_argument('--'+key,type=float,default=default)
    p.add_argument('--output',type=Path,default=CONTROL/'numbered_speed.inc')
    a=p.parse_args()
    generate(a.radius,a.lateral,a.traction,a.coast,a.corner_limit,a.straight_limit,a.output,a.wheel_limit)
