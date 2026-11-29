import csv
from pathlib import Path
from statistics import median
import matplotlib.pyplot as plt

base = Path(__file__).resolve().parent
with (base / 'sdk.csv').open() as stream:
    rows = list(csv.DictReader(stream))
commands = [r for r in rows if r['event'] == 'command']
states = [r for r in rows if r['event'] == 'state']
assert len(commands) == 16 and all(r['dock'] == '1' for r in states)
fig, axes = plt.subplots(1, 2, sharex=True, sharey=True, figsize=(9, 4), layout='constrained')
scores = []
for i in range(1, len(commands), 2):
    cmd = commands[i]
    start = float(cmd['relative_s'])
    stop = float(commands[i+1]['relative_s']) if i+1 < len(commands) else next(float(r['relative_s']) for r in rows if r['event']=='done' and float(r['relative_s'])>start) + .49
    g = [r for r in states if start <= float(r['relative_s']) < stop]
    off = next(j for j,r in enumerate(g) if r['in_position'] == '0')
    ready = next(j for j in range(off+1,len(g)) if g[j]['in_position'] == '1')
    height = [float(r['lift_mm']) for r in g]
    t = [float(r['relative_s'])-start for r in g]
    recovery = height[ready]-min(height[off:ready+1])
    duration = float(cmd['duration_s'])
    scores.append((i//2+1, duration, recovery, t[ready]))
    ax = axes[int(duration > .6)]
    line, = ax.plot(t[:ready+1], height[:ready+1], label=f'Lower {i//2+1}')
    ax.plot(t[ready],height[ready],'o',color=line.get_color())
    ax.set(title=f'{duration:.2f} s requested',xlabel='Time since command (s)')
for ax in axes:
    ax.axhline(52,color='gray',ls='--',lw=.8)
    ax.legend(fontsize=8)
axes[0].set_ylabel('Reported lift height (mm)')
fig.savefig(base/'pace.png',dpi=150)
with (base/'results.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow(('lower','duration_s','recovery_mm','ready_s'))
    w.writerows(scores)
for duration in (.45,.75):
    group=[r for r in scores if r[1]==duration]
    print(duration, 'median recovery, ready',median(r[2] for r in group),median(r[3] for r in group), 'recoveries',[round(r[2],2) for r in group])
print(len(states),'states')
