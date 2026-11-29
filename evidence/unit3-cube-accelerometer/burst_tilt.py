"""Test disturbance persistence using raw XYZ and independent stationary controls."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
captures={'Upright rest':base/'resting.csv','Side rest':base.parent/'unit3-wheelstand/R8/settled.csv.gz','Undock attempt':base/'undock-check.csv'}
fig,axes=plt.subplots(2,3,figsize=(12,6),layout='constrained',sharex='col',sharey='row')
scores=[]
def angle(a,b):
    return np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b)),np.dot(a,b)))
for col,(label,path) in enumerate(captures.items()):
    data=np.genfromtxt(path,delimiter=',',names=True).reshape(-1,3)
    assert np.all(data['slot']==[0,1,2])
    short='sec' in data.dtype.names
    t=data['sec'][:,0] if short else data['pod_rx_unix_ns'][:,0]*1e-9
    t=t-t[0]
    count=np.stack([data[k if short else k+'_counts'] for k in 'xyz'],axis=-1)
    xyz=count/8192.
    means=xyz.mean(axis=1)
    excursion=np.linalg.norm(np.diff(xyz,axis=1),axis=2).max(axis=1)*1000
    # Require the same number of observations on both sides of each candidate.
    candidates=np.arange(36,len(t)-36)
    peak=candidates[np.argmax(excursion[candidates])]
    pre=means[peak-36:peak-4].mean(axis=0)
    post=means[peak+5:peak+37].mean(axis=0)
    center=t[peak]
    nine=slice(peak-4,peak+5)
    bg=np.r_[excursion[:peak-4],excursion[peak+5:]]
    a,b=axes[:,col]
    a.plot(t-center,excursion,lw=.8)
    a.axvspan(t[peak-4]-center,t[peak+4]-center,color='orange',alpha=.25)
    # Eight-packet non-overlapping means visualize tilt without mixing the windows.
    groups=np.arange(len(t)//8*8).reshape(-1,8)
    b.plot(t[groups].mean(axis=1)-center,[angle(pre,m) for m in means[groups].mean(axis=1)],'.-',lw=.8)
    b.axhline(angle(pre,post),ls='--',color='black',lw=.8)
    b.set_xlabel('Seconds from selected peak')
    a.set_title(label)
    late=means[-32:].mean(axis=0)
    comparisons=[angle(means[j-36:j-4].mean(axis=0),means[j+5:j+37].mean(axis=0)) for j in candidates]
    scores.append([label,len(t),peak,center,excursion[peak],np.median(bg),np.sum(excursion[nine]**2)/np.sum(excursion**2),angle(pre,post),angle(pre,late),np.linalg.norm(post-pre)*1000,int(data['tap_count'][peak-4,0]) if not short else '',int(data['tap_count'][peak+4,-1]) if not short else '',np.median(comparisons),np.percentile(comparisons,95)])
axes[0,0].set_ylabel('Peak within-packet step (mg)')
axes[1,0].set_ylabel('Apparent tilt from local baseline (°)')
fig.savefig(base/'burst-tilt.png',dpi=150)
with (base/'burst-tilt.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('capture packets peak_index peak_seconds peak_mg background_median_mg nine_packet_squared_step_fraction pre_post_deg pre_end_deg vector_shift_mg tap_before tap_after sliding_median_deg sliding_p95_deg'.split())
    w.writerows(scores)
for s in scores: print(s)
