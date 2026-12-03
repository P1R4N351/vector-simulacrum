"""Compare pad contact time constants at fixed release conditions and packet phase."""
import csv
import gzip
import os
import subprocess
import tempfile
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
base = here.parents[1]
def read(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path,"rt") as f:
        return list(csv.DictReader(f))

def axes(rows):
    return np.array([[int(r[k]) for k in "xyz"] for r in rows])/8192

parser=argparse.ArgumentParser()
parser.add_argument("--adjacent-phase",action="store_true")
adjacent=parser.parse_args().adjacent_phase
prefix="adjacent-" if adjacent else ""
records = []
traces = {}
observed = {}
with tempfile.TemporaryDirectory() as tmp:
    for run, source, stamp, slot, phase in [
            ("shelf",base/"S22B/cube.csv.gz",37.020336,1,10),
            ("pickup",base.parent/"R5/cube.csv.gz",39.980848,0,0)]:
        if adjacent: phase += 5
        raw = read(source)
        i = next(i for i,r in enumerate(raw) if float(r["sec"])==stamp and int(r["slot"])==slot)
        ref = axes(raw[i:i+5])
        observed[run] = ref
        for ms in (4,8,12,16,24,32):
            dest=Path(tmp)/f"{run}-{ms}.csv"
            env={**os.environ,"VECTOR_PACKET_CSV":str(dest),"VECTOR_RELEASE_PAD_MS":str(ms)}
            subprocess.run(["node","browser_impact_slip.mjs",run,"--rotation-sweep","--camera-midpoint"],cwd=base,env=env,check=True)
            travel=next(float(r["horizontal_mm"]) for r in read(Path(str(dest)+".travel.csv")) if int(r["phase_ms"])==phase)
            sim=axes([r for r in read(dest) if int(r["phase_ms"])==phase])
            idx=[j for j in range(slot,len(sim)-4,3) if np.max(np.linalg.norm(sim[j:j+2],axis=1))<.05]
            assert len(idx)<=1
            errors=[np.nan]*4
            if idx:
                v=sim[idx[0]:idx[0]+5]
                traces[run,ms]=v
                diff=(v[2:]-ref[2:])**2
                errors=[np.sqrt(np.mean(diff)),*np.sqrt(np.mean(diff,axis=0))]
            records.append([run,ms,phase,travel,*errors])

eligible=[r for r in records if r[0]=="shelf" and 11.3<=r[3]<=12.1 and np.isfinite(r[4])]
best=12 if adjacent else min(eligible,key=lambda r:r[4])[1]
print("shelf choice",best)
fig,ax=plt.subplots(1,3,figsize=(11,3.7),layout="constrained")
for run,color in [("shelf","#0072b2"),("pickup","#d55e00")]:
    r=[row for row in records if row[0]==run]
    ax[0].plot([a[1] for a in r],[a[4] for a in r],"o-",label=run,color=color)
    if run=="shelf": ax[1].plot([a[1] for a in r],[a[3] for a in r],"o-",color=color)
    print(run,[(a[1],round(a[3],2),round(a[4],3)) for a in r])
ax[1].axhspan(11.3,12.1,color="gray",alpha=.2,label="Camera interval")
for a in ax[:2]:
    a.set_xlabel("Pad contact time constant (ms)")
    a.legend()
ax[0].set_ylabel("Impact XYZ RMSE (g)")
ax[1].set_ylabel("Shelf travel (mm)")
ax[2].plot(range(3),observed["pickup"][2:,2],"ko-",label="Physical")
for ms in sorted({8,best}):
    if ("pickup",ms) in traces: ax[2].plot(range(3),traces["pickup",ms][2:,2],"o--",label=f"{ms} ms")
ax[2].set(xticks=range(3),xlabel="Pickup slot after low-force pair",ylabel="Chip Z (g)")
ax[2].legend()
fig.savefig(here/(prefix+"transfer.png"),dpi=160)
with (here/(prefix+"scores.csv")).open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("release pad_ms phase_ms horizontal_mm xyz_rmse_g x_rmse_g y_rmse_g z_rmse_g".split())
    w.writerows(records)
