"""Compare equally long passive dock intervals after deduplicating six-axis IMU reports."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
runs = [('Night','Nov 26 23:26',root.parent/'docked-idle-imu'/'unit-C.csv'),
        ('Day A','Nov 29 13:45',root/'physical.csv'),
        ('Day B','Nov 29 13:47',root/'physical-b.csv'),
        ('Day D','Nov 29 13:52',root/'physical-d.csv')]
scores = []
for label,stamp,p in runs:
    a = np.genfromtxt(p,delimiter=',',names=True)
    t = a[a.dtype.names[0]]-a[a.dtype.names[0]][0]
    a = a[(t>=3)&(t<43)]
    assert np.all(a['status'].astype(int)&4096)
    left,right = ('wl','wr') if 'wl' in a.dtype.names else ('left_mm_s','right_mm_s')
    assert np.max(abs(a[left])+abs(a[right]))==0
    v = np.column_stack([a[k] for k in ['ax','ay','az','gx','gy','gz']])
    v = v[np.r_[True,np.any(np.diff(v,axis=0)!=0,axis=1)]]
    v[:,:3] /= 9.80665
    v[:,3:] *= 180/np.pi
    scores.append([label, stamp, len(a),len(v),np.rad2deg(np.mean(a['head_rad'])),np.mean(a['lift_mm']),*v.var(axis=0,ddof=1)])
with (root/'day-night.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('run local_end reports fresh head_deg lift_mm ax_var_mg2 ay_var_mg2 az_var_mg2 gx_var_dps2 gy_var_dps2 gz_var_dps2'.split())
    w.writerows(scores)
y = np.array([row[6:] for row in scores])
fig,axes=plt.subplots(1,2,figsize=(9,3.5),layout='constrained')
for j,(ax,unit) in enumerate(zip(axes,['Acceleration variance (mg²)','Angular-rate variance ((°/s)²)'])):
    for i,row in enumerate(scores):
        ax.plot(np.arange(3)+(i-1.5)*.035,y[i,3*j:3*j+3],'.-',label=row[0],alpha=.85)
    ax.set_xticks(range(3),['X','Y','Z'])
    ax.set_ylabel(unit)
    ax.set_ylim(bottom=0)
axes[0].legend()
fig.savefig(root/'day-night.png',dpi=150)
print(y[1:].mean(axis=0)/y[0])
