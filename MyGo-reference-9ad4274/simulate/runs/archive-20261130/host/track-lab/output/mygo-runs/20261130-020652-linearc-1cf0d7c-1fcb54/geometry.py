"""Compare wheel-axle paths on the registered floor photograph. Run with the directory of this file as cwd or pass a batch path."""
from pathlib import Path
import sys,json
import numpy as np
from PIL import Image
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from scipy.spatial import cKDTree

def load(path):
    return json.loads((path/'telemetry.json').read_bytes())

def sample(run):
    points=np.array([[f['x'], f['y']] for f in run['frames']])
    measured=np.r_[0,np.linalg.norm(np.diff(points,axis=0),axis=1).cumsum()]
    s=np.arange(0,measured[-1],.005)
    return np.column_stack([np.interp(s,measured,points[:,i]) for i in range(2)])

def segment_distance(points,corners):
    edges=np.roll(corners,-1,axis=0)-corners
    t=np.clip(((points[:,None,:]-corners)*edges).sum(axis=2)/(edges*edges).sum(axis=1),0,1)
    return np.linalg.norm(points[:,None,:]-corners-t[:,:,None]*edges,axis=2).min(axis=1)

def window(points,corner,length):
    i=np.argmin(np.linalg.norm(points-corner,axis=1))
    if np.linalg.norm(points[i]-corner)>.5:raise ValueError('Expected exterior corner not reached')
    n=round(length/.005)
    return points[max(0,i-n):i+n+1]

def statistics(run,ref,corners):
    p=sample(run); q=sample(ref); out=[]
    for corner in corners:
        a,b=window(p,corner,.35),window(q,corner,.35)
        da=cKDTree(window(q,corner,.8)).query(a)[0]
        db=cKDTree(window(p,corner,.8)).query(b)[0]
        edges=100*segment_distance(a,corners)
        out.append(dict(reference_p95_cm=round(100*max(np.quantile(da,.95),np.quantile(db,.95)),2),
                        reference_max_cm=round(100*max(max(da),max(db)),2),
                        nominal_p95_cm=round(np.quantile(edges,.95),2),nominal_max_cm=round(max(edges),2)))
    return out

def main(root):
    archive=root.parent
    lab=archive.parent.parent
    cfg=json.loads((lab/'ground-model.json').read_bytes()); W,H=cfg['span_x_m'],cfg['span_y_m']
    corners=np.array([(0,0),(0,H),(W,H),(W,0)])
    low=load(archive/'20261130-011437-1cf0d7c-7830d7/run-01')
    prior=load(archive/'20261130-013847-pivot-compare-7c3c38/run-02')
    candidate=load(root/'run-01')
    cases={'low':low,'prior':prior,'candidate':candidate,'candidate20':load(root/'run-06'),'candidate85':load(root/'run-07')}
    m={k:statistics(r,low,corners) for k,r in cases.items()}
    (root/'corner-errors.json').write_text(json.dumps(m,indent=2,allow_nan=False),'utf8')
    plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
    fig,axs=plt.subplots(2,2,figsize=(9.6,7.8))
    img=np.asarray(Image.open(lab/'track.jpg'))
    for i,(ax,(x,y),sx,sy) in enumerate(zip(axs.flat,corners,[1,1,-1,-1],[1,-1,-1,1])):
        x0,x1=sorted((x-.13*sx,x+.34*sx));y0,y1=sorted((y-.13*sy,y+.34*sy))
        ax.imshow(img,extent=[-32.5/250,(img.shape[1]-32.5)/250,(img.shape[0]-32.5)/250,-32.5/250],aspect='equal')
        for r,col,style,width in [(prior,'#ff854b','-',2.0),(low,'#76e2fc','--',2.1),(candidate,'#b8f560','-',1.9)]:
            pts=sample(r)
            ax.plot(pts[:,0],pts[:,1],c=col,ls=style,lw=width)
        ax.set(xlim=(x0,x1),ylim=(y1,y0),xticks=[],yticks=[])
        ax.set_title(f'第{i+1}弯　距低速轨迹 {m["prior"][i]["reference_p95_cm"]:.1f} → {m["candidate"][i]["reference_p95_cm"]:.1f} cm',fontsize=12)
        ax.plot([x0+.025,x0+.125],[y1-.035]*2,c='white',lw=2); ax.text(x0+.075,y1-.046,'10 cm',ha='center',color='white',fontsize=8,bbox={'facecolor':'#212838','edgecolor':'none','alpha':.72,'pad':1})
    fig.suptitle('四个外角的车轴中心轨迹',fontsize=18,y=.98)
    fig.legend([Line2D([0],[0],color=c,lw=3,ls=s) for c,s in [('#4894a7','--'),('#e87743','-'),('#6e9d18','-')]],['8 圈/秒参考','上一高速方案','本次贴线方案'],loc='upper center',bbox_to_anchor=(.5,.932),ncol=3,frameon=False)
    fig.subplots_adjust(top=.845,bottom=.065,hspace=.23,wspace=.1,left=.055,right=.945)
    fig.text(.5,.02,'同一张赛道贴图。距离按行程取样，两条轨迹互相比较，取较大方向的第 95 百分位。',ha='center',fontsize=9,color='#465162')
    fig.savefig(root/'four-corners.png',dpi=140);plt.close(fig)
    return m

if __name__=='__main__':
    root=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parent
    main(root)

