"""Convergence of packet-slot acceleration and final travel at fixed releases."""
import csv
import gzip
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
base = here.parents[1]

def rows(path):
    with (gzip.open if path.suffix=='.gz' else open)(path,'rt') as f:
        return list(csv.DictReader(f))

def axes(data):
    return np.array([[int(r[k]) for k in 'xyz'] for r in data])/8192

scores = []
fig, panels = plt.subplots(2,3,sharex=True,sharey=True,figsize=(10,6),layout='constrained')
with TemporaryDirectory() as folder:
    out=Path(folder)/'packets.csv'
    for i,(run,source,stamp,slot,plot_phase) in enumerate([
        ('shelf',base/'S22B/cube.csv.gz',37.020336,1,10),
        ('pickup',base.parent/'R5/cube.csv.gz',39.980848,0,0)]):
        real=rows(source)
        idx=next(i for i,r in enumerate(real) if float(r['sec'])==stamp and int(r['slot'])==slot)
        obs=axes(real[idx:idx+10])
        for j,ax in enumerate(panels[i]):
            ax.plot(range(1,11),obs[:,j],'ko-',ms=3,label='Recorded')
            ax.set_title(f'{run.capitalize()} · {"XYZ"[j]}')
        for n in (1,2,4,8):
            subprocess.run(['node','browser_impact_slip.mjs',run,'--rotation-sweep','--camera-midpoint'],
                           cwd=base,env={**os.environ,'VECTOR_PACKET_CSV':str(out),'VECTOR_LANDING_SUBSTEPS':str(n)},check=True)
            data=rows(out)
            baseline=rows(base/f'release-pitch/{run}-mid.csv.gz')
            if n==1: assert data==baseline
            for key in ['phase_ms','packet_ms','slot','step_after_release']:
                assert [r[key] for r in data]==[r[key] for r in baseline]
            travel=rows(Path(str(out)+'.travel.csv'))
            for phase in range(0,30,5):
                samples=axes([r for r in data if int(r['phase_ms'])==phase])
                hits=[k for k in range(slot,len(samples)-9,3) if np.linalg.norm(samples[k:k+2],axis=1).max()<.05]
                assert len(hits)<=1
                err=tail=None
                if hits:
                    wave=samples[hits[0]:hits[0]+10]
                    sq=(wave-obs)**2
                    err,tail=np.sqrt(sq[2:5].mean()),np.sqrt(sq[5:].mean())
                    if phase==plot_phase:
                        for j,ax in enumerate(panels[i]): ax.plot(range(1,11),wave[:,j],'.--',label=f'{1/n:g} ms')
                distance=next(float(r['horizontal_mm']) for r in travel if int(r['phase_ms'])==phase)
                scores.append([run,1/n,phase,bool(hits),err,tail,distance])
            group=[r for r in scores if r[:2]==[run,1/n] and r[3]]
            print(run,1/n,len(group),np.mean([r[4] for r in group]),np.mean([r[5] for r in group]),group[0][-1])
for ax in panels[-1]:ax.set_xlabel('Sample slot')
for ax in panels[:,0]:ax.set_ylabel('Specific force (g)')
panels[0,0].legend(fontsize=7)
fig.savefig(here/'impact.png',dpi=150)
with (here/'scores.csv').open('w') as stream:
    w=csv.writer(stream,lineterminator='\n')
    w.writerow(['run','physics_step_ms','phase_ms','matches_pair','impact_rmse_g','following_rmse_g','travel_mm'])
    w.writerows(scores)
