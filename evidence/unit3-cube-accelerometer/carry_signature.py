"""Apply rest-derived thresholds to a disturbed shelf and a filmed cube carry."""
from pathlib import Path
import csv
import matplotlib.pyplot as plt
import numpy as np

base=Path(__file__).resolve().parent
def features(path):
    data=np.genfromtxt(path,delimiter=',',names=True).reshape(-1,3)
    assert np.all(data['slot']==[0,1,2])
    side='sec' in data.dtype.names
    time=data['sec'][:,0] if side else data['pod_rx_unix_ns'][:,0]*1e-9
    xyz=np.stack([data[k if side else k+'_counts'] for k in 'xyz'],axis=-1)/8192
    step=np.linalg.norm(np.diff(xyz,axis=1),axis=2).max(axis=1)*1000
    avg=xyz.mean(axis=1)
    ref=avg[:32].mean(axis=0)
    angle=np.full(len(avg),np.nan)
    for j in range(32,len(avg)):
        v=avg[j-7:j+1].mean(axis=0)
        angle[j]=np.degrees(np.arctan2(np.linalg.norm(np.cross(ref,v)),ref@v))
    return time,step,angle

rest=[features(base/'resting.csv'),features(base.parent/'unit3-wheelstand/R8/settled.csv.gz')]
step_cut=max(step[32:].max() for _,step,_ in rest)
tilt_cut=max(np.nanmax(tilt) for _,_,tilt in rest)
print('Frozen thresholds',step_cut,tilt_cut)
with (base/'action-times.csv').open() as f:
    actions=list(csv.DictReader(f))
def stamp(event,action):
    return float(next(r['pod_unix_s'] for r in actions if r['event']==event and r['action']==action))
zero=stamp('begin','pickup')
place=stamp('begin','place')-zero
placed=stamp('end','place')-zero
rows=[]
fig,axes=plt.subplots(2,2,figsize=(11,5.5),layout='constrained',sharex='col')
for col,(name,filename) in enumerate([('Undock check','undock-check.csv'),('Filmed carry','pickup.csv')]):
    t,step,tilt=features(base/filename)
    t=t-(t[0] if col==0 else zero)
    phases=[('undock',-1,np.inf)] if col==0 else [('before pickup',-np.inf,0),('pickup',0,stamp('end','pickup')-zero),('two loaded turns',stamp('begin','turn loaded')-zero,place),('placement',place,placed),('after placement',stamp('begin','disconnect')-zero,stamp('begin','disconnect')-zero+.9)]
    for phase,a,b in phases:
        use=(t>=a)&(t<b)&np.isfinite(tilt)
        s=step[use]; h=tilt[use]
        rows.append([phase,len(s),s.max(),np.median(h),h.max(),sum(s>step_cut),sum(h>tilt_cut),sum((s>step_cut)&(h>tilt_cut))])
    show=(np.isfinite(tilt))&(t<(placed+1.2 if col else np.inf))
    for ax,val,limit in zip(axes[:,col],(step,tilt),(step_cut,tilt_cut)):
        ax.plot(t[show],val[show],lw=.85)
        ax.axhline(limit,color='gray',ls='--')
        ax.set_yscale('symlog',linthresh=1)
        if col:
            for edge in [0,phases[1][2],place,placed]:ax.axvline(edge,color='gray',lw=.65)
    axes[0,col].set_title(name)
    axes[1,col].set_xlabel('Seconds since '+('pickup command' if col else 'first receipt'))
axes[0,0].set_ylabel('Largest slot step (mg)')
axes[1,0].set_ylabel('Apparent tilt (degrees)')
fig.savefig(base/'carry-signature.png',dpi=150)
with (base/'carry-signature.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('phase packets peak_mg median_deg peak_deg step_exceeds tilt_exceeds both_exceed'.split())
    w.writerows(rows)
for r in rows:print(*r)
