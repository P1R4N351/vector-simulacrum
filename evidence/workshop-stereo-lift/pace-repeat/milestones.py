import csv
from pathlib import Path
from statistics import median
import matplotlib.pyplot as plt

base = Path(__file__).resolve().parent
def read(name):
    with (base / name).open() as f:
        return list(csv.DictReader(f))

rows = read('sdk.csv')
states = [r for r in rows if r['event']=='state']
commands = [r for r in rows if r['event']=='command']
done = [r for r in rows if r['event']=='done']
sim = read('replay.csv')
assert [float(r['s']) for r in sim] == [float(r['relative_s']) for r in states]
assert all(r['result']=='completed' for r in read('returns.csv'))
fig, axes = plt.subplots(2,4,figsize=(12,6),sharex=True,sharey=True,layout='constrained')
scores = []
for i in range(1,len(commands),2):
    start = float(commands[i]['relative_s'])
    end = float(commands[i+1]['relative_s']) if i+1<len(commands) else float(done[i]['relative_s'])+.49
    indices = [j for j,r in enumerate(sim) if start<=float(r['s'])<end]
    t = [float(sim[j]['s'])-start for j in indices]
    ax = axes.flat[i//2]
    for name,source in [('Physical',states),('MuJoCo',sim)]:
        h = [float(source[j]['lift_mm']) for j in indices]
        off = next(k for k,j in enumerate(indices) if source[j]['in_position']=='0')
        ready = next(k for k in range(off+1,len(h)) if source[indices[k]]['in_position']=='1')
        low = min(range(off,ready+1),key=h.__getitem__)
        def crossing(level):
            return next((t[k] for k in range(off,ready+1) if h[k]<=level),None)
        initial=float(source[indices[0]-1]["lift_mm"])
        scores.append([i//2+1,commands[i]['duration_s'],name,crossing(58),crossing(52),t[low],h[low],t[ready],h[ready]-h[low],initial,crossing(initial-6)])
        line, = ax.plot(t[:ready+1],h[:ready+1],label=name)
        ax.scatter(t[ready],h[ready],color=line.get_color(),s=20)
    ax.axhline(52,color='gray',lw=.6,ls='--')
    ax.set_title(f"Lower {i//2+1} · {commands[i]['duration_s']} s")
axes[0,0].legend()
fig.supxlabel('Seconds after command · dot marks first ready packet')
fig.supylabel('Lift height (mm)')
fig.savefig(base/'pace-replay.png',dpi=150)
with (base/'milestones.csv').open('w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('lower duration_s source first_le_58_s first_le_52_s first_min_s min_mm ready_s recovery_mm precommand_mm first_drop_6mm_s'.split())
    w.writerows(scores)
for duration in sorted({r[1] for r in scores}):
    for name in ('Physical','MuJoCo'):
        g=[r for r in scores if r[1:3]==[duration,name]]
        print(duration,name,'at 52',sum(r[4] is not None for r in g),'medians 58/min time/min height/ready/recovery',*[round(median(r[k] for r in g),3) for k in (3,5,6,7,8)])
