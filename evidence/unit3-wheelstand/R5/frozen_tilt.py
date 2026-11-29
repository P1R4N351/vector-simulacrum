"""Transfer original turn's scalar response to a separate held cube and four reverses."""
import csv
import sys
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

base=Path(__file__).resolve().parent
sys.path.insert(0,str(base.parents[1]/'unit3-cube-accelerometer'))
from replay_turns import predicted

def read(name):
    return np.genfromtxt(base/name,delimiter=',',names=True)
c=read('cube.csv.gz').reshape(-1,3)
assert np.all(c['slot']==[0,1,2])
packets=np.stack([c[k] for k in 'xyz'],axis=-1)
keep=np.r_[True,np.any(np.diff(packets,axis=0)!=0,axis=(1,2))]
t=c['sec'][keep,0]
measured=packets[keep].mean(axis=1)/8192
upright=measured[:32].mean(axis=0)
held=measured[(t>=29)&(t<31.5)].mean(axis=0)
unit=held/np.linalg.norm(held)
q=np.r_[1+unit[2],np.cross(unit,[0,0,1])]
q/=np.linalg.norm(q)
with (base/'actions.csv').open() as f:
    actions=[r for r in csv.DictReader(f) if r['action']=='reverse inward']
windows=[(f'Reverse {i+1}',float(a['sec']),float(b['sec'])) for i,(a,b) in enumerate(zip(actions[::2],actions[1::2],strict=True))]
windows.append(('Post-reverse hold',38,39.5))
r=read('state.csv.gz')
r=r[(r['sec']>=29)&(r['sec']<39.8)]
path=np.rec.fromarrays([r[k] for k in ('head','lift','left','right')],names='head_rad,lift_mm,left_mmps,right_mmps')
rt,raw=predicted(r['sec']-29,path,q)
v=np.column_stack([np.interp(t,rt+29,col) for col in raw.T])
def angle(vec):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(upright,vec),axis=-1),vec@upright))
def filtered(vec):
    return angle(np.array([vec[i-7:i+1].mean(axis=0) for i in range(7,len(t))]))
ts=t[7:]
obs=filtered(measured)
rigid=filtered(v)
constant=np.full_like(rigid,angle(held))
gain=.4135148504840422
conditions={'Pre-move hold':constant,'Rigid replay':rigid,'Frozen gain':constant+gain*(rigid-constant)}
ref=(ts>=29.5)&(ts<31.5)
centered=rigid+np.median(obs[ref])-np.median(rigid[ref])
conditions['Rigid, baseline aligned']=centered
conditions['Frozen gain, baseline aligned']=np.median(obs[ref])+gain*(centered-np.median(obs[ref]))
fig,ax=plt.subplots(figsize=(10,4),layout='constrained')
show=(ts>=31.5)&(ts<=39.5)
ax.plot(ts[show],obs[show],'k.-',ms=3,label='Cube sensor')
scores=[]
for name,y in conditions.items():
    ax.plot(ts[show],y[show],label=name)
    for part,lo,hi in windows:
        mask=(ts>=lo)&(ts<hi)
        scores.append([part,name,sum(mask),np.median(obs[mask]),np.median(y[mask]),np.mean(abs(y[mask]-obs[mask]))])
for part,lo,hi in windows[:-1]:
    ax.axvline(lo,color='.65',ls=':',lw=.8)
ax.set(xlabel='Seconds from undock request',ylabel='Apparent tilt from initial cube orientation (°)')
ax.legend(ncol=2)
fig.savefig(base/'frozen-tilt.png',dpi=150)
with (base/'frozen-tilt.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('window prediction packets measured_median_deg predicted_median_deg mae_deg'.split())
    w.writerows(scores)
for row in scores:print(*row)
