"""Compute one within-minute variance per sensor axis for matched docked holds."""
from pathlib import Path
import csv
import sys
import numpy as np
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parent
start=1795456800  # 13:00 EST on capture day
a=np.loadtxt(sys.argv[1],delimiter=',',skiprows=1)
minute=np.floor((a[:,0]-start)/60).astype(int)
rows=[]
for m in range(360):
    b=a[minute==m]
    if len(b)<950 or np.ptp(b[:,0])<58:
        continue
    status=b[:,11].astype(int)
    if (not np.all(status & 4096) or np.any(b[:,9:11])
            or np.max(abs(np.degrees(b[:,7])-3.313))>.1
            or np.max(abs(b[:,8]-32))>.1):
        continue
    v=b[:,1:7]
    v=v[np.r_[True,np.any(np.diff(v,axis=0)!=0,axis=1)]]
    v[:,:3]/=9.80665
    v[:,3:]=np.degrees(v[:,3:])
    rows.append([m,len(b),len(v),np.median(np.degrees(b[:,13])),*v.var(axis=0,ddof=1),
                 int(status[0]) if np.all(status==status[0]) else -1])
with (root/'minutes.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('min_after_13 reports distinct pitch_deg ax_mg2 ay_mg2 az_mg2 gx_dps2 gy_dps2 gz_dps2 uniform_status'.split())
    w.writerows(rows)
v=np.array(rows)
mid=13+(v[:,0]+.5)/60
fig,axes=plt.subplots(2,1,sharex=True,figsize=(9,6),layout='constrained')
for j,ax in enumerate(axes):
    for i,k in enumerate('XYZ'):
        ax.scatter(mid,v[:,4+3*j+i],s=5,label=k,alpha=.65)
    ax.set_yscale('log')
    ax.set_ylabel(['Acceleration variance (mg²)','Gyro variance ((°/s)²)'][j])
    ax.legend(ncol=3)
axes[1].set_xlabel('Local hour (EST), November 23')
fig.savefig(root/'variance.png',dpi=150)
for lo,hi in [(13,14),(14,16),(16,17),(17,19)]:
    sub=v[(mid>=lo)&(mid<hi)]
    print(lo,hi,len(sub),np.median(sub[:,4:10],axis=0),np.percentile(sub[:,4], [10,90]))
print('retained',len(v),int(sum(v[:,1])))
