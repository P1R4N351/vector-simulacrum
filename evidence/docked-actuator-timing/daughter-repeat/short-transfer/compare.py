"""Compare packet-bracketed 41 to 38 mm crossing times and early dwell."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))
def crossing(x,y,h):
    idx=np.flatnonzero((x[1:]>=0)&(y[:-1]>h)&(y[1:]<=h))
    if not len(idx):
        return np.full(3,np.nan)
    k=idx[0]
    return [x[k],x[k]+(h-y[k])*(x[k+1]-x[k])/(y[k+1]-y[k]),x[k+1]]

units=sorted(here.glob("unit*/recording.csv"))
fig,axes=plt.subplots(len(units),2,figsize=(10,3*len(units)),squeeze=False,layout="constrained",sharex=True,sharey=True)
scores=[]
for ax,path in zip(axes,units):
    unit=path.parent.name
    raw=read(path)
    states=[r for r in raw if r["event"]=="state"]
    sim=read(path.parent/"replay.csv")
    t=np.array([float(r["s"]) for r in states])
    assert np.array_equal(t,[float(r["s"]) for r in sim])
    cmds=[r for r in raw if r["event"]=="command" and r["target_mm"]=="32"]
    assert len(cmds)==6
    for trial,c in enumerate(cmds):
        x=t-float(c["s"])
        mask=(x>=-.2)&(x<1.05)
        xx=x[mask]
        dur=float(c["duration_s"])
        a=ax[int(dur>.2)]
        row=[unit,trial+1,dur]
        intervals=[]
        steps=[]
        for data,color,label in [(states,"#222222","Physical"),(sim,"#0072b2","Frozen")]:
            y=np.array([float(r["lift_mm"]) for r in data])[mask]
            start=np.median(y[xx<0])
            first=crossing(xx,y,start-.7)[1]
            high=np.array(crossing(xx,y,41))
            low=np.array(crossing(xx,y,38))
            band=(low-high[::-1])*1000
            intervals.append(band)
            steps.append(float(np.max(-np.diff(y[xx>=0]))))
            row.extend([start,1000*first,band[1]])
            a.plot(xx,y,".-",ms=3,lw=1,alpha=.7,color=color,label=label if trial in (0,1) else None)
        error=intervals[1]-intervals[0][::-1]
        scores.append(row+list(error)+steps)
        a.set_title(f"{unit} · {1000*dur:.0f} ms request")
    for a in ax:
        a.axhspan(38,41,color="gray",alpha=.09)
        a.legend()
        a.set_ylabel("Lift height (mm)")
for a in axes[-1]: a.set_xlabel("Seconds from command")
fig.savefig(here/"overlay.png",dpi=150)
with (here/"scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("unit trial request_s robot_start_mm robot_onset_ms robot_band_ms sim_start_mm sim_onset_ms sim_band_ms error_low_ms error_ms error_high_ms robot_max_step_mm sim_max_step_mm".split())
    w.writerows(scores)
for unit in [p.parent.name for p in units]:
    for dur in (.132,.6):
        s=np.array([r[3:] for r in scores if r[0]==unit and r[2]==dur])
        print(unit,dur,"medians start/onset/band (physical; sim); bracketed error",np.round(np.median(s,axis=0),1),"resolved",sum((s[:,6]>0)|(s[:,8]<0)))
