"""Predict target crossing using information available when the encoder first reaches 58 mm."""
import csv
from pathlib import Path
from statistics import mean
import matplotlib.pyplot as plt

base = Path(__file__).resolve().parent
sessions = ['recovery', 'recovery-repeat', 'hold-crossover', 'pace-repeat']

def examples(session):
    with (base.parent / session / 'sdk.csv').open() as f:
        rows = list(csv.DictReader(f))
    commands = [i for i, r in enumerate(rows) if r['event'] == 'command']
    out = []
    for i, end in zip(commands, commands[1:]+[len(rows)]):
        cmd = rows[i]
        if float(cmd['target']) != 52:
            continue
        samples = [r for r in rows[i:end] if r['event']=='state']
        off = next(j for j,r in enumerate(samples) if r['in_position']=='0')
        ready = next(j for j in range(off+1,len(samples)) if samples[j]['in_position']=='1')
        active = samples[off:ready+1]
        j = next(j for j,r in enumerate(active) if float(r['lift_mm'])<=58)
        assert j>=2 and float(active[j]['lift_mm'])>52
        # Endpoint slope over two packet intervals; only present and preceding data.
        a,b = active[j-2],active[j]
        dt = float(b['relative_s'])-float(a['relative_s'])
        v = (float(a['lift_mm'])-float(b['lift_mm']))/dt
        low = min(float(r['lift_mm']) for r in active[j:])
        out.append((session,len(out)+1,cmd.get('duration_s',0.6),dt,v,low,int(low<=52)))
    return out

def balanced(rows, threshold):
    return mean(mean((r[4]>=threshold)==bool(y) for r in rows if r[-1]==y) for y in (0,1))

rows = [r for session in sessions for r in examples(session)]
train = [r for r in rows if r[0]!=sessions[-1]]
speeds = sorted({r[4] for r in train})
cuts = [speeds[0]-1, *((a+b)/2 for a,b in zip(speeds,speeds[1:])), speeds[-1]+1]
# Prefer the smallest cut in a tie, predicting crossing for more cases.
cut = max(cuts,key=lambda c: balanced(train,c))
with (base/'midpoint.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('session lower duration_s window_s descent_mmps minimum_mm crossed predicted'.split())
    w.writerows([*r,int(r[4]>=cut)] for r in rows)
print('threshold',cut)
fig,axes=plt.subplots(1,2,figsize=(9,4),sharex=True,sharey=True,layout='constrained')
for ax,subset,title in zip(axes,[train,rows[len(train):]],['Earlier runs','Held-out pace run']):
    for session in sessions:
        g=[r for r in subset if r[0]==session]
        if g: ax.scatter([r[4] for r in g],[r[5] for r in g],label=session,alpha=.8)
    ax.axvline(cut,color='gray',ls='--')
    ax.axhline(52,color='black',lw=.8)
    ax.set_title(title)
    ax.legend(fontsize=8)
    tp=sum(r[4]>=cut and r[-1] for r in subset)
    tn=sum(r[4]<cut and not r[-1] for r in subset)
    print(title,'n positives TP TN',len(subset),sum(r[-1] for r in subset),tp,tn,'balanced',balanced(subset,cut))
axes[0].set_ylabel('Lowest sampled height through ready (mm)')
fig.supxlabel('Downward speed at first sample at or below 58 mm (mm/s)')
fig.savefig(base/'midpoint.png',dpi=150)
