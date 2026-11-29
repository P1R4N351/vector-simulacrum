"""Measure the excursion in a common 1.6 s window after a nearby target is commanded."""
import csv
from pathlib import Path
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
def read(name):
    with (base/name).open() as f:
        return list(csv.DictReader(f))

rows=read('sdk.csv')
states=[r for r in rows if r['event']=='state']
sim=read('replay.csv')
original=read('original.csv')
assert all(float(a['relative_s'])==float(b['s']) for a,b in zip(states,sim,strict=True))
times=[float(r['relative_s']) for r in states]
assert all(r['dock']=='1' for r in states)
fig,axes=plt.subplots(2,4,figsize=(11,5),sharex=True,sharey=True,layout='constrained')
scores=[]
for i,m in enumerate(r for r in rows if r['event']=='probe'):
    start=float(m['relative_s'])
    before=max(j for j,t in enumerate(times) if t<start)
    js=[j for j,t in enumerate(times) if start<=t<start+1.6]
    ax=axes.flat[i]
    for name,src in [('Physical',states),('Previous',original),('Revised',sim)]:
        initial=float(src[before]['lift_mm'])
        h=[float(src[j]['lift_mm']) for j in js]
        ready=[src[j]['in_position']=='1' for j in js]
        ax.plot([times[j]-start for j in [before]+js],[initial]+h,label=name)
        scores.append([i+1,m['target'],name,initial,h[-1],max(abs(v-initial) for v in h),int(not all(ready))])
    ax.set_title(f"{i+1} · {m['target']} mm")
    ax.axhline(float(m['target']),color='gray',ls='--',lw=.7)
axes[0,0].legend(fontsize=8)
fig.supxlabel('Seconds since probe command marker')
fig.supylabel('Lift encoder height (mm)')
fig.savefig(base/'near-targets.png',dpi=150)
with (base/'excursions.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('cycle target_mm source initial_mm final_mm excursion_mm ready_cleared'.split())
    w.writerows(scores)
for row in scores:print(*row)
