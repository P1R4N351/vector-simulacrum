"""Validate target-entry tolerance separately from full state evolution."""
from pathlib import Path
import csv
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
def read(name):
    with (base/name).open() as f:
        return list(csv.DictReader(f))

rows=read('sdk.csv')
states=[r for r in rows if r['event']=='state']
sim=read('replay.csv')
assert all(s['dock']=='1' for s in states)
assert all(float(a['relative_s'])==float(b['s']) for a,b in zip(states,sim,strict=True))
times=[float(r['s']) for r in sim]
fig,axes=plt.subplots(2,4,sharex=True,sharey=True,figsize=(11,5.2),layout='constrained')
scores=[]
for i,mark in enumerate(r for r in rows if r['event']=='probe'):
    t=float(mark['relative_s'])
    target=float(mark['target'])
    before=max(k for k,v in enumerate(times) if v<t)
    js=[k for k,v in enumerate(times) if t<=v<t+1.6]
    ax=axes.flat[i]
    out=[i+1,target]
    for name,data in [('Measured',states),('Canonical',sim)]:
        initial=float(data[before]['lift_mm'])
        delta=[float(data[k]['lift_mm'])-initial for k in js]
        gap=target-initial
        excursion=max(map(abs,delta))
        out.extend([initial,gap,excursion,int(excursion>.15),int(any(data[k]['in_position']=='0' for k in js))])
        ax.plot([times[k]-t for k in js],delta,label=name)
    out.append(int(abs(out[3])>=5))
    scores.append(out)
    ax.set_title(f'{i+1} · {out[3]:+.1f} mm request')
    ax.axhline(out[3],ls=':',lw=.8,color='gray')
axes[0,0].legend(fontsize=8)
fig.supxlabel('Seconds from probe marker')
fig.supylabel('Encoder travel from own starting height (mm)')
fig.savefig(base/'boundary.png',dpi=150)
with (base/'boundary.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow(['probe','target_mm',*[s+'_'+key for s in ('physical','sim') for key in ('initial_mm','gap_mm','excursion_mm','moved','flag_cleared')],'rule_at_physical_start'])
    w.writerows(scores)
for r in scores:print(r[0],*[round(r[k],3) for k in (3,4,5,6,8,9,10,11,12)])
print('SDK state packets',len(states))
