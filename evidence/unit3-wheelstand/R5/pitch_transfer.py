"""Predict cube gravity-vector deflection from SDK pitch with a fixed azimuth."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
cube=np.genfromtxt(base/'cube.csv.gz',delimiter=',',names=True).reshape(-1,3)
assert np.all(cube['slot']==[0,1,2])
xyz=np.stack([cube[k] for k in 'xyz'],axis=-1)
keep=np.r_[True,np.any(np.diff(xyz,axis=0)!=0,axis=(1,2))]
t=cube['sec'][keep,0]
v=xyz[keep].mean(axis=1)/8192
ref=(t>=29)&(t<31.5)
g=v[ref].mean(axis=0)
u=g/np.linalg.norm(g)
basis=np.cross(u,[0,1,0])
basis/=np.linalg.norm(basis)
other=np.cross(u,basis)
robot=np.genfromtxt(base/'state.csv.gz',delimiter=',',names=True)
pitch=np.interp(t,robot['sec'],robot['pitch'])
d=pitch-pitch[ref].mean()
with (base/'actions.csv').open() as f:
    moves=[r for r in csv.DictReader(f) if r['action']=='reverse inward']
def avg(a):
    return np.array([a[i-7:i+1].mean(axis=0) for i in range(7,len(a))])
def normalize(a):
    return a/np.linalg.norm(a,axis=-1,keepdims=True)
def angles(a,b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b),axis=-1),np.sum(a*b,axis=-1)))
cosine=avg(np.cos(d))[:,None]
sine=avg(np.sin(d))[:,None]
def prediction(theta):
    tangent=basis*np.cos(theta)+other*np.sin(theta)
    return normalize(cosine*u+sine*tangent)
obs=normalize(avg(v))
ts=t[7:]
masks=[(ts>=float(a['sec']))&(ts<float(b['sec'])) for a,b in zip(moves[::2],moves[1::2],strict=True)]
train=masks[0]|masks[1]
# Unit gain, no fitted amplitude or lag. Circular grid absorbs unknown yaw and sign.
grid=np.deg2rad(np.arange(360))
best=min(grid,key=lambda theta:np.mean(angles(obs[train],prediction(theta)[train])**2))
predict=prediction(best)
fig,ax=plt.subplots(figsize=(9,4.4),layout='constrained')
show=(ts>=31.6)&(ts<37.25)
ax.plot(ts[show],angles(obs[show],u),'.-',label='Cube sensor')
ax.plot(ts[show],angles(predict[show],u),label='SDK pitch prediction')
ax.axvline(ts[masks[2]][0],ls=':',color='.4',label='Held-out moves begin')
ax.set(xlabel='Seconds from undock command',ylabel='Direction change from pre-move gravity (°)')
ax.legend()
fig.savefig(base/'pitch-transfer.png',dpi=150)
rows=[]
for i,mask in enumerate(masks):
    measured=angles(obs[mask],u)
    predicted=angles(predict[mask],u)
    residual=angles(obs[mask],predict[mask])
    rows.append([i+1,sum(mask),np.degrees(best),max(measured),max(predicted),np.mean(measured),np.mean(residual),np.mean(np.abs(measured-predicted))])
with (base/'pitch-transfer.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('move packets azimuth_deg measured_peak_deg predicted_peak_deg constant_error_deg pitch_error_deg best_possible_direction_error_deg'.split())
    w.writerows(rows)
for r in rows: print(*r)
