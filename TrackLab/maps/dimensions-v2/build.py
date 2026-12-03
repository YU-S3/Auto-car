"""Build the simulation floor from the corrected arrows on slide one (cm)."""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.linalg import null_space
from scipy.optimize import LinearConstraint, linprog, minimize

HERE = Path(__file__).resolve().parent
LAB = HERE.parents[1]
sys.path.insert(0, str(LAB))
from prepare_map import write_luma
from survey_geometry import XP, YP, labels, numbered_route
from draw_floor import render

# IDs belong to the numeric label on the revised slide. Endpoints are named
# features in track-design.png, including both edges at the top of the inner box.
X = """
109 L E   113 E led0   115 led0 led1   117 led1 fork0   303 fork0 fork1
121 fork1 coil0   123 coil0 coil1   125 coil1 R
127 shoulder B   129 B lc0   131 lc0 lc1   133 lc1 wave0   135 wave0 wave1   279 wave1 E
137 C D   139 D source0   141 source1 E   143 source0 source1   145 C D   147 B C
274 E transistor   149 transistor F   243 F G
153 G itop0   305 itop0 itop1   155 itop1 J   165 G H
159 H res0   161 res0 res1   163 res1 J   167 J R
171 bd0 bd1   173 circ0 circ1   175 circ1 bd0   177 L C   179 C p10
181 p10 p11   183 p11 p20   185 p20 p21   187 p21 H   189 H circ0   191 bd1 R
"""
Y = """
111 T midtri0   119 T forkbase   151 icap0 box   169 rail rlamp0   193 T lbar   195 lbar ltri1
197 arm btri0   199 ltri1 llamp0   201 btri0 btri1   203 btri1 low
205 llamp0 llamp1   207 llamp1 Z   209 inner ctri0   211 ctri0 ctri1
213 ctri1 low   215 low Z   217 inner dtri0   219 dtri0 dtri1   221 dtri1 low
223 midtri0 midtri1   225 midtri1 inner   227 inner trans0   229 trans0 trans1
231 trans1 cap0   233 cap0 Z   235 rail cap20   237 cap20 Z
239 box gcap0   241 gcap0 gcap1   157 gcap1 rail   245 rail htri0
247 htri0 htri1   249 htri1 Z   251 forkbase icap0
253 box jcap0   255 jcap0 jcap1   257 jcap1 rail   259 rail Z
261 T bat0   263 bat0 bat1   265 bat1 sw0   267 sw0 sw1   269 sw1 rail
271 rlamp0 rlamp1   273 rlamp1 Z
"""
TOP = (109,113,115,117,303,121,123,125)
BOTTOM = (177,179,181,183,185,187,189,173,175,171,191)
LEFT = (193,195,199,205,207)
RIGHT = (261,263,265,267,269,169,271,273)
BOX_TOP, BOX_BOTTOM = (153,305,155), (165,159,161,163)
BOX_LEFT, BOX_RIGHT = (239,241,157), (253,255,257)
# Lock the outline, compact symbols, known junctions and the short lower-left
# interval. All other rows explicitly represent clear spans between features.
FIXED_X = {*TOP, 131,135,143,274,305,165,161,171,173,177,181,185}
FIXED_Y = {*LEFT,*RIGHT,111,119,151,201,211,219,223,229,233,237,241,247,255,
           *BOX_LEFT,253}

def measurements(table):
    tokens = iter(table.split())
    return [(int(i), a, b) for i,a,b in zip(tokens,tokens,tokens)]

def positions(names, measurements, dimensions, allowance, fixed, anchors):
    """Meet exact constraints, then distribute remaining closures over clear runs."""
    keys=list(names)
    hard, goals = [], []
    def row(terms):
        return np.asarray([terms.get(k,0) for k in keys],dtype=float)
    for terms,cm in anchors:
        hard.append((row(terms),cm))
    for i,a,b in measurements:
        cm=dimensions[i]+allowance.get(i,0)
        vec=row({a:-1,b:1})
        if i in fixed:
            hard.append((vec,cm))
        else:
            # Minimize fractional stretch of clear spans. Short gaps are costly.
            goals.append((vec/cm,1.0))
    A,target=map(np.asarray,zip(*hard))
    B,desired=map(np.asarray,zip(*goals))
    base=np.linalg.lstsq(A,target,rcond=None)[0]
    freedom=null_space(A)
    M=B@freedom
    wanted=desired-B@base
    if np.linalg.matrix_rank(M)!=M.shape[1]:
        raise ValueError("A landmark is not constrained by any measurement")
    # First minimize the worst fractional change of any remaining straight.
    # Among equally good closures choose the least total squared strain.
    signed=np.vstack((M,-M))
    limits=np.column_stack((signed,-np.ones(len(signed))))
    opt=linprog(np.r_[np.zeros(M.shape[1]),1.],A_ub=limits,b_ub=np.r_[wanted,-wanted],
                bounds=[(None,None)]*M.shape[1]+[(0,None)],method='highs')
    if not opt.success:
        raise ValueError(opt.message)
    peak=opt.x[-1]+1e-7
    fit=minimize(lambda z:np.sum((M@z-wanted)**2),opt.x[:-1],
                 jac=lambda z:2*M.T@(M@z-wanted),method='SLSQP',
                 constraints=[LinearConstraint(M,wanted-peak,wanted+peak)],
                 options={'ftol':1e-12,'maxiter':1000})
    if not fit.success or max(abs(M@fit.x-wanted))>peak+1e-7:
        raise ValueError(f"Straight compensation failed: {fit.message}")
    result=base+freedom@fit.x
    if not np.allclose(A@result,target,rtol=0,atol=1e-7):
        raise ValueError("Inconsistent hard constraints or undetermined landmarks")
    return dict(zip(keys,result))

def main():
    dims=labels(HERE/'survey.pptx')
    x,y=measurements(X),measurements(Y)
    if sorted(i for i,_,_ in x+y)!=sorted(dims):
        raise ValueError("Check every numeric measurement on slide 1")
    def length(chain):
        return sum(dims[i] for i in chain)
    width,height=length(BOTTOM),length(LEFT)
    box_width,box_height=length(BOX_TOP),length(BOX_LEFT)
    top_short=width-length(TOP)
    box_short=box_width-length(BOX_BOTTOM)
    allow={121:top_short/2,125:top_short/2,265:height-length(RIGHT),
           159:box_short/2,163:box_short/2,257:box_height-length(BOX_RIGHT)}
    xp=dict(XP,itop0=2853.5,itop1=2898.5)
    mx=positions(xp,x,dims,allow,FIXED_X,[
        ({'L':1},0),({'R':1},width),({'J':1,'G':-1},box_width),
        ({'fork0':1,'fork1':1,'I':-2},0),({'itop0':1,'itop1':1,'I':-2},0),
        # The lower right spur meets the left bar of the bottom diode diagonally.
        # Scale its unlabelled horizontal offset by the measured symbol width.
        ({'bd0':1,'J':-1},(XP['bd0']-XP['J'])*dims[171]/(XP['bd1']-XP['bd0'])),
        ({'p10':1,'p11':1,'E':-2},0),({'p20':1,'p21':1,'F':-2},0)])
    my=positions(YP,y,dims,allow,FIXED_Y,[
        ({'T':1},0),({'Z':1},height),({'rail':1,'box':-1},box_height),
        # Artwork-only shoulder rise at the unmeasured left sloping lead.
        ({'lbar':1,'arm':-1},(YP['lbar']-YP['arm'])*height/(YP['Z']-YP['T'])),
        ({'trans0':1,'trans1':1,'rail':-2},0)])
    start,vertices,markers=numbered_route(mx,my)
    audit=[]
    for axis,items,coord,locked in [('x',x,mx,FIXED_X),('y',y,my,FIXED_Y)]:
        for i,a,b in items:
            fitted=coord[b]-coord[a]
            audit.append(dict(text_id=i,axis=axis,ends=[a,b],label_cm=dims[i],
                              allocated_cm=round(allow.get(i,0),3),model_cm=round(fitted,3),
                              residual_cm=round(fitted-dims[i],3),fixed=i in locked))
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()
    reference=HERE.parent/'dimensions-v1/route-reference.jpg'
    chains={k:{'survey_cm':length(chain),'model_cm':round(sum(
            next(r['model_cm'] for r in audit if r['text_id']==i) for i in chain),2)}
            for k,chain in [('top',TOP),('bottom',BOTTOM),('left',LEFT),('right',RIGHT),
                            ('box_top',BOX_TOP),('box_bottom',BOX_BOTTOM),
                            ('box_left',BOX_LEFT),('box_right',BOX_RIGHT)]}
    for a,b in [('top','bottom'),('left','right'),('box_top','box_bottom'),('box_left','box_right')]:
        if abs(chains[a]['model_cm']-chains[b]['model_cm'])>.01:
            raise ValueError(f"Open rectangle on {a}/{b}")
    layout=dict(id=HERE.name,texture=f'maps/{HERE.name}/floor.png',origin_px=[70,56],span_px=[1300,470],
                route_reference_sha256=digest(reference),diagram_sha256=digest(HERE/'survey.pptx'),
                artwork_sha256=digest(LAB/'track-design.png'),span_x_m=width/100,span_y_m=height/100,
                start_x_m=round(start/100,6),extent_chains_cm=chains,
                x_cm={k:round(v,4) for k,v in mx.items()},y_cm={k:round(v,4) for k,v in my.items()},
                vertices_m=vertices.round(6).tolist(),markers=markers,
                dimensions=sorted(audit,key=lambda v:v['text_id']))
    floor=render(LAB/'track-design.png',mx,my,xp,YP,layout['origin_px'],layout['span_px'])
    floor.save(HERE/'floor.png')
    write_luma(HERE/'floor.png',HERE/'floor-luma.js','DIMENSIONS_V2_FLOOR_LUMA')
    (HERE/'course.json').write_text(json.dumps(layout,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    print(json.dumps(chains))

if __name__=='__main__':
    main()
