"""Fit one proper rotation to three signed impact samples and freeze it on pickup."""
import csv
import gzip
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
center = (0, 0, 0)
cases = defaultdict(list)
with gzip.open(here.parent/"packets.csv.gz", "rt") as stream:
    for row in csv.DictReader(stream):
        site = tuple(int(row[f"chip_{a}_mm"]) for a in "xyz")
        key = (row["run"], site, int(row["phase_ms"]))
        cases[key].append([int(row[k]) for k in ("slot","x","y","z")])
assert len(cases) == 324

def rmse(a, b):
    return float(np.sqrt(np.mean((a-b)**2)))

def align(a, b):
    # With samples as rows, minimize ||a R - b|| subject to det R = +1.
    u, _, vt = np.linalg.svd(a.T @ b)
    sign = 1 if np.linalg.det(u @ vt) > 0 else -1
    r = u @ np.diag([1,1,sign]) @ vt
    assert np.allclose(r.T @ r, np.eye(3)) and np.isclose(np.linalg.det(r),1)
    return r

def angles(a):
    unit = a / np.linalg.norm(a,axis=1)[:,None]
    return np.degrees(np.arccos(np.clip(np.sum(unit[:-1]*unit[1:],axis=1),-1,1)))

refs = {}
signals = {}
rotations = {}
metrics = {}
for run, path, timestamp, slot in [
    ("shelf","../../S22B/cube.csv.gz",37.020336,1),
    ("pickup","../../../R5/cube.csv.gz",39.980848,0),
]:
    with gzip.open(here/path, "rt") as f:
        obs=list(csv.DictReader(f))
    i=next(i for i,r in enumerate(obs) if float(r["sec"])==timestamp and int(r["slot"])==slot)
    refs[run]=ref=np.array([[int(r[a]) for a in "xyz"] for r in obs[i+2:i+5]])/8192
    for key,rows in cases.items():
        if key[0] != run: continue
        data = np.asarray(rows)
        assert np.all(data[:,0] == np.arange(len(rows))%3)
        xyz = data[:,1:]/8192
        match = [i for i in range(slot,len(rows)-4,3) if np.linalg.norm(xyz[i:i+2],axis=1).max()<.05]
        if not match: continue
        assert len(match)==1
        a=xyz[match[0]+2:match[0]+5]
        signals[key]=a
        rotations[key]=r=align(a,ref)
        # Best possible if each sample could be rotated independently.
        bound=rmse(np.linalg.norm(a,axis=1),np.linalg.norm(ref,axis=1))/np.sqrt(3)
        metrics[key]=[rmse(a,ref),rmse(a@r,ref),bound]
        assert bound <= metrics[key][1]+1e-10 <= metrics[key][0]+2e-10

fit=min((k for k in signals if k[:2]==("shelf",center)),key=lambda k:metrics[k][1])
frozen=rotations[fit]
print("center shelf-fit rotation deg",np.degrees(np.arccos(np.clip((np.trace(frozen)-1)/2,-1,1))),"phase",fit[-1])
with (here/"scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(("run","x_mm","y_mm","z_mm","phase_ms","original_rmse_g","rotation_refit_rmse_g",
                "magnitude_floor_g","shelf_rotation_rmse_g","angle_3_to_4_deg","angle_4_to_5_deg"))
    for k in sorted(signals):
        w.writerow([k[0],*k[1],k[2],*metrics[k],rmse(signals[k]@frozen,refs[k[0]]),*angles(signals[k])])

fig,axes=plt.subplots(2,3,figsize=(10,5),layout="constrained",sharex=True,sharey=True)
for axrow,run in zip(axes,refs):
    keys=[k for k in signals if k[0]==run]
    ck=[k for k in keys if k[1]==center]
    # Use the baseline's phase in each recording for the paired comparison.
    k=min(ck,key=lambda k:metrics[k][0])
    print(run,"phase",k[-1],"native, refit, floor",metrics[k],"frozen",rmse(signals[k]@frozen,refs[run]),
          "frozen at training phase", (run,center,fit[-1]) in signals,
          "best unrestricted",min(metrics[q][1] for q in keys),"floor",min(metrics[q][2] for q in keys),
          "measured angles", angles(refs[run]),"sim center angles",angles(signals[k]))
    for j,ax in enumerate(axrow):
        for a,style,label in [(refs[run],"ko-","Physical"),(signals[k],"C0o--","Native axes"),
                               (signals[k]@frozen,"C3o:","Shelf-fitted axes")]:
            ax.plot([3,4,5],a[:,j],style,label=label)
        ax.set(title=f"{run.capitalize()} · {'XYZ'[j]}",xticks=[3,4,5])
    axrow[0].set_ylabel("Acceleration (g)")
axes[0,0].legend(fontsize=7)
for ax in axes[-1]: ax.set_xlabel("Sample slot")
fig.savefig(here/"axes.png",dpi=155)

# A mounting correction would rotate the already measured non-parallel gravity references too.
with (here/"../../compound-tilt.csv").open() as f:
    shelf_gravity=next(r for r in csv.DictReader(f) if r["window"]=="late" and r["reference"]=="flat-corrected")
with (here/"../../../R5/carry-attitude.csv").open() as f:
    pickup_gravity=next(r for r in csv.DictReader(f) if r["window"]=="Post-reverse hold")
gravity={"shelf":[float(shelf_gravity["up_"+a]) for a in "xyz"],
         "pickup":[float(pickup_gravity["mean_"+a+"_g"]) for a in "xyz"]}
for run,g in gravity.items():
    g=np.asarray(g)
    print(run,"gravity displacement (deg)",angles(np.stack([g,g@frozen]))[0])
    peak=np.argmax(np.linalg.norm(refs[run],axis=1))
    print(run,"peak magnitude, maximum aligned norm",np.linalg.norm(refs[run][peak]),
          max(np.linalg.norm(a[peak]) for k,a in signals.items() if k[0]==run))
