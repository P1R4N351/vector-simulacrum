"""Compare early wheelstand acceleration directions in fixed command-relative windows."""
import csv
import gzip
import io
from pathlib import Path
import subprocess
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
def read(run,name):
    path=f"HEAD:evidence/unit3-wheelstand/{run}/{name}"
    b=subprocess.check_output(["git","show",path],cwd=here)
    return list(csv.DictReader(io.StringIO((gzip.decompress(b) if name.endswith(".gz") else b).decode())))
def angle(a,b):
    return np.rad2deg(np.arctan2(np.linalg.norm(np.cross(a,b),axis=-1),np.sum(a*b,axis=-1)))

fig,axs=plt.subplots(3,2,figsize=(10,6.5),sharex=True,layout="constrained")
scores=[]
for j,run in enumerate(("W4","W8")):
    start=next(float(r["sec"]) for r in read(run,"actions.csv") if r["kind"]=="begin" and r["action"]=="pop_a_wheelie")
    raw=read(run,"cube.csv.gz")
    robot=read(run,"state.csv.gz")
    rt=np.array([float(r["sec"])-start for r in robot])
    counts=np.array([[int(r[a]) for a in "xyz"] for r in raw])/8192
    assert np.array_equal([int(r["slot"]) for r in raw],np.arange(len(raw))%3)
    t=np.array([float(r["sec"])-start for r in raw[::3]])
    means=counts.reshape(-1,3,3).mean(axis=1)
    ref=np.median(means[(t>=.8)&(t<1.25)],axis=0)
    ranges=[(.8,1.25),(1.8,2.2),(2.3,2.7),(2.7,3.0)]
    for lo,hi in ranges:
        m=(t>=lo)&(t<hi)
        p=(rt>=lo)&(rt<hi)
        v=np.median(means[m],axis=0)
        lifts=np.array([float(r["lift"]) for r in robot])[p]
        speed=max(max(abs(float(r[k])) for k in ("left","right")) for r,include in zip(robot,p) if include)
        scores.append([run,lo,hi,int(m.sum()),*v,np.linalg.norm(v),angle(ref,v),np.percentile(angle(v,means[m]),90),min(lifts),max(lifts),speed])
    sel=(t>=.5)&(t<=3.2)
    axs[0,j].plot(t[sel],angle(ref,means[sel]),".-",ms=3,lw=.8)
    axs[1,j].plot(t[sel],np.linalg.norm(means[sel],axis=1),".-",ms=3,lw=.8)
    p=(rt>=.5)&(rt<=3.2)
    axs[2,j].plot(rt[p],np.array([float(r["lift"]) for r in robot])[p],".-",ms=3)
    axs[0,j].set_title(run)
    for ax in axs[:,j]:
        for lo,hi in ranges: ax.axvspan(lo,hi,color="gray",alpha=.12)
    axs[2,j].set_xlabel("Seconds from command")
for ax,label in zip(axs[:,0],("Direction change (deg)","Packet-mean force (g)","Fork height (mm)")): ax.set_ylabel(label)
fig.savefig(here/"attitude.png",dpi=160)
with (here/"attitude.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("run start_s end_s packets median_x_g median_y_g median_z_g norm_g direction_change_deg p90_scatter_deg min_lift_mm max_lift_mm max_abs_wheel_mmps".split())
    w.writerows(scores)
for r in scores: print(r[0],np.round(r[1:],2))
