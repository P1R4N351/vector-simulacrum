"""Compare apparent cube tilt through both loaded turns at common receipt times."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from replay_turns import predicted

base=Path(__file__).resolve().parent
with (base/'action-times.csv').open() as f:
    events=list(csv.DictReader(f))
starts=[float(e['pod_unix_s']) for e in events if e['event']=='begin' and e['action']=='turn loaded']
outward,back=starts
end=next(float(e['pod_unix_s']) for e in events if e['event']=='begin' and e['action']=='place')
data=np.genfromtxt(base/'pickup.csv',delimiter=',',names=True).reshape(-1,3)
assert np.all(data['slot']==[0,1,2])
t=data['pod_rx_unix_ns'][:,0]*1e-9-outward
physical=np.stack([data[k+'_counts'].mean(axis=1) for k in 'xyz'],axis=1)/8192
upright=physical[:32].mean(axis=0)
stationary=np.median(physical[(t>=-1.7)&(t<=-.2)],axis=0)
a=stationary/np.linalg.norm(stationary)
z=np.array([0.,0.,1.])
quat=np.r_[1+a@z,np.cross(a,z)]
quat/=np.linalg.norm(quat)
robot=np.genfromtxt(base/'robot.csv',delimiter=',',names=True)
clock=robot['pod_unix_s']-outward
window=(clock>-2.1)&(clock<end-outward+.2)
signals={'Measured':physical,'Constant':np.tile(stationary,(len(t),1))}
for name,q in [('Level carry',[1,0,0,0]),('Tilted carry',quat)]:
    rt,v=predicted(clock[window],robot[window],q)
    signals[name]=np.column_stack([np.interp(t,rt,v[:,k]) for k in range(3)])
def angles(v):
    smooth=np.array([v[j-7:j+1].mean(axis=0) for j in range(7,len(v))])
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(upright,smooth),axis=1),smooth@upright))
ts=t[7:]
traces={k:angles(v) for k,v in signals.items()}
# Test whether the outward turn supports a transferable dynamic response.
train=(ts>=0)&(ts<back-outward)
variation=traces['Tilted carry']-traces['Constant']
gain=np.clip(np.dot(variation[train],(traces['Measured']-traces['Constant'])[train])/np.dot(variation[train],variation[train]),0,1)
traces['Outward-fitted gain']=traces['Constant']+gain*variation
print('outward gain',gain)
fig,ax=plt.subplots(figsize=(8,4),layout='constrained')
select=(ts>=-.4)&(ts<end-outward)
scores=[]
for label,y in traces.items():
    ax.plot(ts[select],y[select],'.-' if label=='Measured' else '-',label=label)
    for turn,mask in [('Outward',(ts>=0)&(ts<back-outward)),('Return',(ts>=back-outward)&(ts<end-outward))]:
        vals=y[mask]
        scores.append([turn,label,len(vals),np.median(vals),min(vals),max(vals),np.mean(np.abs(vals-traces['Measured'][mask]))])
ax.axvline(back-outward,color='gray',ls=':')
ax.set(xlabel='Seconds from outward turn command',ylabel='Apparent tilt from shelf baseline (°)')
ax.legend()
fig.savefig(base/'turn-tilt.png',dpi=150)
with (base/'turn-tilt.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('turn condition packets median_deg min_deg max_deg mae_deg'.split())
    w.writerows(scores)
for s in scores:print(*s)
