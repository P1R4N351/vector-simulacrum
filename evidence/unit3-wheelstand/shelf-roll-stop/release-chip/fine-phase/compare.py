"""Score fixed releases at every 1 ms packet phase and verify the six coarse controls."""
import csv
import gzip
import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
base = here.parents[1]

def read(path):
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path,'rt') as stream:
        return list(csv.DictReader(stream))

def axes_g(rows):
    return np.array([[int(r[a]) for a in 'xyz'] for r in rows])/8192

scores = []
fig, panels = plt.subplots(2,3,sharex=True,sharey=True,figsize=(10,5.7),layout='constrained')
with TemporaryDirectory() as tmp:
    for panel,(run,source,stamp,slot) in enumerate([
        ('shelf',base/'S22B/cube.csv.gz',37.020336,1),
        ('pickup',base.parent/'R5/cube.csv.gz',39.980848,0)]):
        out = Path(tmp)/'packets.csv'
        subprocess.run(['node','browser_impact_slip.mjs',run,'--rotation-sweep','--camera-midpoint','--fine-phase'],
                       cwd=base,check=True,env={**os.environ,'VECTOR_PACKET_CSV':str(out)})
        packets = read(out)
        assert [r for r in packets if int(r['phase_ms'])%5==0] == read(base/f'release-pitch/{run}-mid.csv.gz')
        travel = read(Path(str(out)+'.travel.csv'))
        distance = [float(r['horizontal_mm']) for r in travel]
        print(run,'range of final travel (mm)',min(distance),max(distance))
        physical = read(source)
        first = next(i for i,r in enumerate(physical) if float(r['sec'])==stamp and int(r['slot'])==slot)
        obs = axes_g(physical[first:first+10])
        waves = {}
        for phase in range(30):
            raw = axes_g([r for r in packets if int(r['phase_ms'])==phase])
            indices = [i for i in range(slot,len(raw)-9,3) if np.linalg.norm(raw[i:i+2],axis=1).max()<.05]
            assert len(indices)<=1
            if not indices:
                scores.append([run,phase,False,None,None,None]); continue
            wave = raw[indices[0]:indices[0]+10]
            waves[phase] = wave
            sq = (wave-obs)**2
            scores.append([run,phase,True,np.sqrt(sq[2:5].mean()),np.sqrt(sq[5:].mean()),np.linalg.norm(wave[2:5],axis=1).max()])
        candidates = [r for r in scores if r[0]==run and r[2]]
        best = min(candidates,key=lambda r:r[3])
        coarse = min((r for r in candidates if r[1]%5==0),key=lambda r:r[3])
        print(run,'qualifying',len(waves),'best',best,'coarse',coarse,'max peak',max(r[-1] for r in candidates))
        for j,ax in enumerate(panels[panel]):
            vals = np.stack(list(waves.values()))[:,:,j]
            ax.fill_between(range(1,11),vals.min(0),vals.max(0),color='0.9',label='Qualifying phases')
            ax.plot(range(1,11),obs[:,j],'ko-',label='Recorded',ms=3)
            ax.plot(range(1,11),waves[best[1]][:,j],'.--',label=f'Best impact ({best[1]} ms)')
            ax.axvline(5.5,color='gray',ls=':')
            ax.set_title(f'{run.capitalize()} · {"XYZ"[j]}')
        panels[panel,0].legend(fontsize=7)
for ax in panels[-1]: ax.set_xlabel('Sample slot')
for ax in panels[:,0]: ax.set_ylabel('Specific force (g)')
fig.savefig(here/'phase-overlay.png',dpi=150)
with (here/'scores.csv').open('w') as f:
    w = csv.writer(f,lineterminator='\n')
    w.writerow(['run','phase_ms','matches_pair','impact_rmse_g','following_rmse_g','impact_peak_g'])
    w.writerows(scores)
