"""Compare orientation-independent specific force on the shared recorder receipt clock."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

root=Path(__file__).resolve().parent
files=sorted(root.glob('rest*-cube.csv'))
fig,axes=plt.subplots(len(files),1,squeeze=False,figsize=(9,2.6*len(files)),layout='constrained')
scores=[]
for ax,path in zip(axes[:,0],files):
    run=path.stem.split('-')[0]
    c=np.genfromtxt(path,names=True,delimiter=',')
    r=np.genfromtxt(root/f'{run}-robot.csv',names=True,delimiter=',')
    xyz=np.stack([np.column_stack([c[k+str(i)] for k in 'xyz']) for i in range(3)],axis=1)
    cu=np.linalg.norm(xyz.mean(axis=1),axis=1)*1000/8192
    xyzr=np.column_stack([r[k] for k in ('ax','ay','az','gx','gy','gz')])
    fresh=np.r_[True,np.any(np.diff(xyzr,axis=0)!=0,axis=1)]
    valid=(r['sec']>=1)&(r['sec']<c['sec'][-1]-1)
    assert np.all(r['left'][valid]==0) and np.all(r['right'][valid]==0)
    assert np.all(r['status'][valid].astype(int)&4096)
    assert np.ptp(r['head'][valid])<.01 and np.ptp(r['lift'][valid])<1
    t=r['sec'][valid&fresh]
    y=np.linalg.norm(xyzr[valid&fresh,:3],axis=1)/9.80665
    # Nearest packet within 40 ms, avoiding interpolation across missed deliveries.
    ix=np.searchsorted(c['sec'],t)
    ix-=abs(t-c['sec'][ix-1])<abs(c['sec'][ix]-t)
    aligned=abs(c['sec'][ix]-t)<=.04
    x,y,t=cu[ix][aligned],y[aligned],t[aligned]
    x-=np.median(x); y-=np.median(y)
    assert len(y)>20
    corr=np.corrcoef(x,y)[0,1]
    null=[np.corrcoef(np.roll(x,j),y)[0,1] for j in range(len(y)//4,3*len(y)//4)]
    q=np.percentile(null,[2.5,97.5])
    ax.plot(t,x,'.-',lw=.7,label='Cube');ax.plot(t,y,'.-',lw=.7,label='Head')
    ax.set(ylabel='Centered magnitude (mg)',title=run)
    scores.append([run,len(c),len(y),c['sec'][-1],np.std(x,ddof=1),np.std(y,ddof=1),corr,*q])
axes[0,0].legend()
axes[-1,0].set_xlabel('Seconds from first cube packet')
fig.savefig(root/'paired.png',dpi=150)
with (root/'paired.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n');w.writerow('run packets matched duration_s cube_sd_mg robot_sd_mg correlation shifted_low shifted_high'.split());w.writerows(scores)
for row in scores:print(*row)
