"""Compare pitch and wheel-derived acceleration on held-out cube packet directions."""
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
ts=t[7:]
obs=normalize(avg(v))
masks=[(ts>=float(a['sec']))&(ts<float(b['sec'])) for a,b in zip(moves[::2],moves[1::2],strict=True)]
train=masks[0]|masks[1]
speed=(robot['left']+robot['right'])/2
clock=robot['sec']
assert np.all(np.diff(clock)>=0)
grid=np.deg2rad(np.arange(360))
fig,ax=plt.subplots(figsize=(10,4.4),layout='constrained')
show=(ts>=31.6)&(ts<37.25)
ax.plot(ts[show],angles(obs[show],u),'k.-',label='Cube sensor')
rows=[]
for width in (.06,.12,.24):
    acc=(np.interp(t+width/2,clock,speed)-np.interp(t-width/2,clock,speed))/(9806.65*width)
    for name in ('Constant','Pitch','Acceleration','Combined'):
        vertical=avg(np.cos(d))[:,None] if name in ('Pitch','Combined') else np.ones((len(ts),1))
        # The direction of the cube's forward axis is unknown. In the combined case
        # also resolve pitch polarity relative to forward acceleration using fit moves only.
        best=None
        for sign in ((1,-1) if name=='Combined' else (1,)):
            horizontal=avg((sign*np.sin(d) if name in ('Pitch','Combined') else np.zeros_like(d))+
                           (acc if name in ('Acceleration','Combined') else 0))[:,None]
            for theta in (grid if name!='Constant' else [0.]):
                pred=normalize(vertical*u+horizontal*(np.cos(theta)*basis+np.sin(theta)*other))
                loss=np.mean(angles(obs[train],pred[train])**2)
                if best is None or loss<best[0]:best=(loss,pred,theta,sign)
        _,pred,theta,sign=best
        if width==.12 and name!='Constant':
            ax.plot(ts[show],angles(pred[show],u),label=name)
        for i,m in enumerate(masks):
            rows.append([width,name,i+1,int(m.sum()),np.degrees(theta),sign,np.mean(angles(obs[m],pred[m])),np.max(angles(pred[m],u))])
ax.axvline(ts[masks[2]][0],ls=':',color='.4',label='Held-out moves')
ax.set(xlabel='Seconds from undock command',ylabel='Direction change from pre-move gravity (°)')
ax.legend(ncol=2)
fig.savefig(base/'accel-transfer.png',dpi=150)
with (base/'accel-transfer.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('width_s model move packets azimuth_deg pitch_polarity mae_deg peak_deg'.split())
    w.writerows(rows)
for width in (.06,.12,.24):
    for model in ('Constant','Pitch','Acceleration','Combined'):
        sel=[r for r in rows if r[0]==width and r[1]==model and r[2]>2]
        print(width,model,round(np.average([r[6] for r in sel],weights=[r[3] for r in sel]),3),[round(r[6],3) for r in sel])
