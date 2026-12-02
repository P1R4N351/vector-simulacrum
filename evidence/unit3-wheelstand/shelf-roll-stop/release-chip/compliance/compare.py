"""Replay rubber corner compliance at fixed releases and score every acquisition phase."""
from pathlib import Path
from tempfile import TemporaryDirectory
import csv
import gzip
import os
import subprocess
import numpy as np
import matplotlib.pyplot as plt

here = Path(__file__).resolve().parent
base = here.parents[1]
def read(path):
    op = gzip.open if path.suffix == '.gz' else open
    with op(path, 'rt') as stream:
        return list(csv.DictReader(stream))

def xyz(rows):
    return np.array([[int(r[k]) for k in 'xyz'] for r in rows])/8192

fig, axes = plt.subplots(2,3,sharex=True,sharey=True,figsize=(10,5.5),layout='constrained')
rows = []
with TemporaryDirectory() as tmp:
    for panel,(run,source,start,slot,plot_phase) in enumerate([
        ('shelf',base/'S22B/cube.csv.gz',37.020336,1,10),
        ('pickup',base.parent/'R5/cube.csv.gz',39.980848,0,0)]):
        real = read(source)
        first = next(i for i,r in enumerate(real) if float(r['sec'])==start and int(r['slot'])==slot)
        obs = xyz(real[first:first+10])
        for j,ax in enumerate(axes[panel]):
            ax.plot(range(1,11),obs[:,j],'ko-',label='Recorded')
            ax.set_title(f'{run} · {"XYZ"[j]}')
        for ms in (4,8,16):
            out = Path(tmp)/'samples.csv'
            subprocess.run(['node','browser_impact_slip.mjs',run,'--rotation-sweep','--camera-midpoint'],
                           cwd=base,env={**os.environ,'VECTOR_RELEASE_RUBBER_MS':str(ms),
                                         'VECTOR_PACKET_CSV':str(out)},check=True)
            packets = read(out)
            if ms==8:
                assert packets==read(base/f'release-pitch/{run}-mid.csv.gz')
            for p in range(0,30,5):
                sim = xyz([r for r in packets if int(r['phase_ms'])==p])
                matches = [i for i in range(slot,len(sim)-9,3)
                           if np.linalg.norm(sim[i:i+2],axis=1).max()<.05]
                assert len(matches)<=1
                if not matches:
                    rows.append((run,ms,p,False,None,None)); continue
                v = sim[matches[0]:matches[0]+10]
                err = np.square(v-obs)
                rows.append((run,ms,p,True,np.sqrt(err[2:5].mean()),np.sqrt(err[5:].mean())))
                if p==plot_phase:
                    for j,ax in enumerate(axes[panel]):
                        ax.plot(range(1,11),v[:,j],'.--',label=f'{ms} ms')
axes[0,0].legend(fontsize=8)
for ax in axes[-1]: ax.set_xlabel('Sample slot')
for ax in axes[:,0]: ax.set_ylabel('Acceleration (g)')
fig.savefig(here/'overlay.png',dpi=150)
with (here/'scores.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow(['run','corner_ms','phase_ms','low_pair','impact_rmse_g','following_rmse_g'])
    w.writerows(rows)
for row in rows:
    if row[3]: print(*row)
