"""Compare time spent traversing fixed height bands, independently of command onset."""
import csv
from pathlib import Path
import sys

import numpy as np
import matplotlib.pyplot as plt

out = Path(__file__).resolve().parent
source = out.parents[3] / "workshop-joints-20261127/lift-duration"
def read(p):
    with p.open() as f:
        return list(csv.DictReader(f))

def crossing(t, y, h):
    k = np.flatnonzero((y[:-1] > h) & (y[1:] <= h))
    if not len(k):
        raise ValueError(f"Missing crossing at {h} mm")
    i = k[0]
    alpha = (h-y[i])/(y[i+1]-y[i])
    return np.array([t[i],t[i]+alpha*(t[i+1]-t[i]),t[i+1]])

records = []
for label, sub, replay in zip(["original","repeat"],[".","short-repeat"],sys.argv[1:],strict=True):
    raw = read(source/sub/"recording.csv")
    robot = [r for r in raw if r["event"] == "state"]
    commands = [r for r in raw if r["event"] == "command"]
    sim = read(Path(replay)/"replay.csv")
    t = np.array([float(r["s"]) for r in robot])
    assert np.array_equal(t,[float(r["s"]) for r in sim])
    for i,cmd in enumerate(commands[1:],1):
        if cmd["target_mm"]!="32" or commands[i-1]["target_mm"]!="44": continue
        use = (t>=float(cmd["s"])) & (t<float(cmd["s"])+1.05)
        tt = t[use]
        segments = []
        for rows in (robot,sim):
            y=np.array([float(r["lift_mm"]) for r in rows])[use]
            assert all(int(r["on_dock"]) for r,include in zip(rows,use) if include)
            c=[crossing(tt,y,h) for h in (41,38,35)]
            segments.append([1000*(end-start[::-1]) for start,end in zip(c,c[1:])])
        for band,actual,model in zip(["41–38","38–35"],*segments):
            lo,delta,hi=model-actual[::-1]
            records.append([label,i,cmd["duration_s"],band,actual[1],model[1],delta,lo,hi])
with (out/"segments.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("session command_index request_s band_mm robot_ms sim_ms sim_minus_robot_ms lower_ms upper_ms".split())
    w.writerows(records)
fig,axes=plt.subplots(1,2,figsize=(10,4.7),layout="constrained",sharey=True)
for ax,request in zip(axes,["0.132","0.6"]):
    for i,band in enumerate(["41–38","38–35"]):
        for j,session in enumerate(["original","repeat"]):
            rows=[r for r in records if r[0]==session and float(r[2])==float(request) and r[3]==band]
            a=np.array([r[4:] for r in rows])
            print(request,band,session,len(a),np.round(np.median(a[:,:3],axis=0)),sum((a[:,3]>0)|(a[:,4]<0)))
            x=i+(.25*j-.125)+np.linspace(-.05,.05,len(a))
            ax.errorbar(x,a[:,2],yerr=[a[:,2]-a[:,3],a[:,4]-a[:,2]],fmt="o",ms=4,
                        color=["#0072B2","#D55E00"][j],alpha=.78,label=session if i==0 else None)
    ax.axhline(0,color=".35",lw=1)
    ax.set(xticks=[0,1],xticklabels=["41 → 38 mm","38 → 35 mm"],title=f"{float(request)*1000:.0f} ms command")
    ax.legend()
axes[0].set_ylabel("Time in band, sim minus robot (ms)")
fig.savefig(out/"segments.png",dpi=150)
