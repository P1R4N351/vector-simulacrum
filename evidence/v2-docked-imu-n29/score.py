"""Compare six-axis update cadence and dispersion at native and one-second scales."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
fig, axes = plt.subplots(2, 2, figsize=(10,6), layout="constrained")
summary = []
for label, filename, color in [('Physical A','physical.csv','C0'), ('Canonical A','canonical.csv','C1'),
                              ('Physical B','physical-b.csv','C2'), ('Canonical B','canonical-b.csv','C3')]:
    a = np.genfromtxt(root / filename, delimiter=',', names=True)
    t = a['sec']-a['sec'][0]
    v = np.column_stack([a[k] for k in ('ax','ay','az','gx','gy','gz')])
    v[:,:3] /= 9.80665
    v[:,3:] *= 180/np.pi
    change = np.r_[True, np.any(np.diff(v,axis=0)!=0,axis=1)]
    print(label, len(t), t[-1], change.sum(), np.median(np.diff(t[change])))
    if label.startswith('Physical'):
        assert np.all((a['status'].astype(int)&4096)!=0)
        assert np.all(a['left_mm_s']==0) and np.all(a['right_mm_s']==0)
    # Use complete one-second intervals, with equal weight for each SDK report.
    means = np.array([v[(t>=s)&(t<s+1)].mean(axis=0) for s in range(int(t[-1]))])
    for j, unit in enumerate(['mg','deg/s']):
        sl = slice(3*j,3*j+3)
        axes[j,0].plot(t[t<4], (v-np.median(v,axis=0))[t<4,3*j], drawstyle='steps-post', color=color, label=label)
        for i,(window,m) in enumerate([('report',v),('1 s',means)]):
            sd = m[:,sl].std(axis=0,ddof=1)
            summary.append([label,unit,window,*sd])
            axes[j,1].plot(np.arange(3)+3*i,sd,'o-',color=color,label=label if i==0 else None)
    axes[0,0].legend()
for j,unit in enumerate(['mg','deg/s']):
    axes[j,0].set_ylabel('Centered X ('+unit+')')
    axes[j,1].set_ylabel('Standard deviation ('+unit+')')
    axes[j,1].set_xticks(range(6),['X','Y','Z','X (1 s)','Y (1 s)','Z (1 s)'])
axes[1,0].set_xlabel('Time from first report (s)')
fig.savefig(root/'overlay.png',dpi=150)
with (root/'scores.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow(['source','unit','window','sd_x','sd_y','sd_z'])
    w.writerows(summary)
