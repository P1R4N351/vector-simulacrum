"""Score a held-out upright cube against 32 seeded web sensor runs."""
from pathlib import Path
import subprocess
import csv
import numpy as np
import matplotlib.pyplot as plt

root=Path(__file__).resolve().parent
a=np.genfromtxt(root/'rest3-cube.csv',names=True,delimiter=',')
slots=np.stack([np.column_stack([a[k+str(s)] for k in 'xyz']) for s in range(3)],axis=1)
# A BLE notification can repeat. Remove exact consecutive duplicates and the recording boundaries.
keep=np.r_[True,np.any(np.diff(slots,axis=0)!=0,axis=(1,2))]
interior=(a['sec']>=1)&(a['sec']<a['sec'][-1]-1)
physical=slots[keep&interior]
n=len(physical)
payload=subprocess.check_output(['node',str(root/'chip-rest.mjs'),str(n)])
sim=np.frombuffer(payload,dtype='<i2').reshape(32,n,3,3)

def metrics(counts):
    g=counts.astype(float)*1000/8192
    mean=g.mean(axis=1)
    scores=[np.linalg.norm(mean.mean(axis=0))]
    for group in [g.reshape(-1,3),mean,*[mean[:n//k*k].reshape(-1,k,3).mean(axis=1) for k in (4,16)]]:
        scores.extend(group.std(axis=0,ddof=1))
    return scores

obs=np.array(metrics(physical))
replays=np.array([metrics(x) for x in sim])
lo,med,hi=np.percentile(replays,[2.5,50,97.5],axis=0)
keys=['mean_vector_magnitude']+[f'{group}_{k}' for group in ('slot','packet','four_packets','sixteen_packets') for k in 'xyz']
with (root/'chip-rest.csv').open('w') as stream:
    w=csv.writer(stream,lineterminator='\n')
    w.writerow(['metric','observed_mg','seed_median_mg','seed_p025_mg','seed_p975_mg','obs_to_median'])
    w.writerows(zip(keys,obs,med,lo,hi,obs/med))
fig,axes=plt.subplots(1,3,figsize=(10,3.6),sharey=True,layout='constrained')
for j,ax in enumerate(axes):
    idx=np.arange(1+j,13,3)
    ax.fill_between(range(4),lo[idx],hi[idx],alpha=.22,label='32-seed central 95%')
    ax.plot(med[idx],'.-',label='Simulator median')
    ax.plot(obs[idx],'ko-',label='Physical cube')
    ax.set_xticks(range(4),['1 slot','1 packet','4 packets','16 packets'],rotation=25)
    ax.set_title('XYZ'[j])
axes[0].set_ylabel('Standard deviation (mg)')
axes[0].legend(fontsize=8)
fig.savefig(root/'chip-rest.png',dpi=150)
print('packets',len(a),n,'repeat interiors',sum(~keep&interior))
