"""Compare the change between disjoint consecutive packet averages at matched sample counts."""
import csv
import json
from pathlib import Path
import subprocess
import matplotlib.pyplot as plt
import numpy as np

base=Path(__file__).resolve().parent
sizes=[1,4,16]
fig,axes=plt.subplots(1,3,figsize=(11,3.9),sharey=True,layout='constrained')
rows=[]
for ax,label,file in zip(axes,['Upright rest','Side rest','Undock check'],[base/'resting.csv',base.parent/'unit3-wheelstand/R8/settled.csv.gz',base/'undock-check.csv']):
    data=np.genfromtxt(file,delimiter=',',names=True).reshape(-1,3)
    assert np.all(data['slot']==[0,1,2])
    cols=['x','y','z'] if 'sec' in data.dtype.names else ['x_counts','y_counts','z_counts']
    means=np.stack([data[k].mean(axis=1) for k in cols],axis=1)
    t=data['sec'][:,0] if 'sec' in data.dtype.names else data['pod_rx_unix_ns'][:,0]*1e-9
    breaks=np.flatnonzero((np.diff(t)>.20)|(np.diff(t)<0))+1
    result=subprocess.run(['node',base/'averaging.mjs'],input=json.dumps(dict(meanCounts=means.mean(axis=0).tolist(),packets=len(means))),text=True,capture_output=True,check=True)
    seeds=[np.array(json.loads(line)) for line in result.stdout.splitlines()]
    def measure(values,n,offset=0):
        diffs=[]
        for seg in np.split(values,breaks):
            seg=seg[offset:]
            length=(len(seg)//(2*n))*2*n
            blocks=seg[:length].reshape(-1,2,n,3).mean(axis=2)
            diffs.extend(blocks[:,1]-blocks[:,0])
        if not diffs:
            return 0,None
        d=np.array(diffs)
        return len(d),np.sqrt((d*d).mean(axis=0)/2)*1000/8192
    observed=[]; bounds=[]
    for n in sizes:
        pairs,xyz=measure(means,n)
        simulations=np.array([measure(s,n)[1] for s in seeds])
        norm=lambda x:np.linalg.norm(x,axis=-1)
        low,mid,high=np.percentile(norm(simulations),[5,50,95])
        offsets=[norm(axis) for count,axis in (measure(means,n,i) for i in range(2*n)) if count>=3]
        rows.append([label,len(means),n,pairs,*xyz,*np.median(simulations,axis=0),norm(xyz),low,mid,high,min(offsets),max(offsets)])
        observed.append(norm(xyz)); bounds.append([low,mid,high])
        print(label,n,pairs,round(norm(xyz),2),*[round(k,2) for k in (low,mid,high)])
    lo,mid,hi=np.array(bounds).T
    ax.fill_between(sizes,lo,hi,alpha=.2)
    ax.plot(sizes,mid,'o-',label='Sim median')
    ax.plot(sizes,observed,'kx-',label='Recorded')
    ax.set(xscale='log',xticks=sizes,xticklabels=sizes,title=label,xlabel='Packets per average')
axes[0].set_ylabel('Three-axis deviation (mg)')
axes[0].legend()
fig.savefig(base/'averaging.png',dpi=150)
with (base/'averaging.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('capture packets block_size pairs x_mg y_mg z_mg sim_x_mg sim_y_mg sim_z_mg norm_mg sim_p05 sim_median sim_p95 offset_min offset_max'.split())
    w.writerows(rows)
