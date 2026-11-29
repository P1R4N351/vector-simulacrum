"""Compare physical motion near packet receipt, and score the unchanged physical slot pattern."""
import csv
import gzip
from collections import defaultdict
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np
from replay import captures,states,last_descent

here=Path(__file__).resolve().parent
streams=defaultdict(list)
with gzip.open(here/"packets.csv.gz","rt") as f:
    for r in csv.DictReader(f):
        streams[r["run"],r["speed_source"],int(r["phase_ms"])].append([int(r[k]) for k in ("slot","x","y","z")])
assert len(streams)==36
fig,axes=plt.subplots(4,2,figsize=(10,8),sharex=True,layout="constrained")
results=[]
for j,(run,(folder,t0)) in enumerate(captures.items()):
    path=here/folder
    robot=states(path)
    window=[r for r in robot if abs(r["sec"]-t0)<=.46]
    ts=np.array([r["sec"]-t0 for r in window])*1000
    with gzip.open(path/"cube.csv.gz","rt") as f: cube=list(csv.DictReader(f))
    slot=1 if run=="shelf" else 0
    idx=next(i for i,r in enumerate(cube) if float(r["sec"])==t0 and int(r["slot"])==slot)
    refs=np.array([[int(r[k]) for k in "xyz"] for r in cube[idx:idx+5]])/8192
    packets=defaultdict(list)
    for r in cube:
        t=1000*(float(r["sec"])-t0)
        if abs(t)<=460:
            packets[t].append(np.linalg.norm([int(r[k])/8192 for k in "xyz"]))
    tc=np.array(list(packets))
    axes[0,j].vlines(tc,[min(v) for v in packets.values()],[max(v) for v in packets.values()],color="C0")
    axes[0,j].scatter(tc,[max(v) for v in packets.values()],s=13,color="C0")
    axes[0,j].set_title("Shelf roll recovery" if run=="shelf" else "Pickup run · set cube down")
    axes[1,j].plot(ts,[r["lift"] for r in window],"o-")
    axes[2,j].plot(ts,[r["left"] for r in window],"o-",label="Left")
    axes[2,j].plot(ts,[r["right"] for r in window],".--",label="Right")
    axes[3,j].plot(ts,[r["gy"] for r in window],"o-",label="Head gyro Y")
    for ax in axes[:,j]:
        ax.axvline(0,color="0.5",ls=":")
        ax.axvline(1000*(float(cube[idx+np.argmax(np.linalg.norm(refs,axis=1))]["sec"])-t0),color="C3",ls="--")
    a,b,speed=last_descent(robot,t0)
    print(run,"descent endpoint ms",1000*(a["sec"]-t0),1000*(b["sec"]-t0),
          "height",a["lift"],b["lift"],"speed",speed)
    for (name,source,phase),stream in streams.items():
        if run!=name: continue
        arr=np.array(stream)
        assert np.all(arr[:,0]==np.arange(len(arr))%3)
        acc=arr[:,1:]/8192
        options=[acc[i:i+5] for i in range(slot,len(arr)-4,3) if np.linalg.norm(acc[i:i+2],axis=1).max()<.05]
        assert len(options)<=1
        error=np.sqrt(np.mean((options[0][2:]-refs[2:])**2)) if options else None
        results.append((run,source,phase,error))
    for source in ("zero","shelf","pickup"):
        hits=[r[3] for r in results if r[:2]==(run,source) and r[3] is not None]
        print(run,source,len(hits),min(hits,default=None))
for ax,label in zip(axes[:,0],["Cube packet range (g)","SDK lift height (mm)","Wheel speed (mm/s)","Head gyro Y (rad/s)"]): ax.set_ylabel(label)
axes[2,0].legend()
for ax in axes[-1]: ax.set_xlabel("Host time from low-force packet receipt (ms)")
fig.savefig(here/"release-context.png",dpi=150)
with (here/"scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(("run","speed_source","phase_ms","impact_rmse_g"))
    w.writerows(results)

with (here/"receipt-gaps.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(("run","packets","median_spacing_ms","gap_before_preceding_packet_ms",
                "gap_to_low_pair_ms","gap_to_next_packet_ms","preceding_last_slot_g"))
    for run,(folder,t0) in captures.items():
        with gzip.open(here/folder/"cube.csv.gz","rt") as src: cube=list(csv.DictReader(src))
        assert all(int(r["slot"])==i%3 for i,r in enumerate(cube))
        ts=np.array([float(r["sec"]) for r in cube[::3]])
        i=np.flatnonzero(ts==t0).item()
        gaps=np.diff(ts)*1000
        last=cube[3*i-1]
        last_norm=np.linalg.norm([int(last[k])/8192 for k in "xyz"])
        w.writerow([run,len(ts),np.median(gaps),*gaps[i-2:i+1],last_norm])
