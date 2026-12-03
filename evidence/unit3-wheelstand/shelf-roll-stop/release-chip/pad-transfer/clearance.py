"""Test matched release heights across the full integer-ms packet cycle."""
import csv
import gzip
import os
from pathlib import Path
import subprocess
import tempfile
import matplotlib.pyplot as plt
import numpy as np

here=Path(__file__).resolve().parent
base=here.parents[1]
def read(path):
    with (gzip.open(path,"rt") if path.suffix==".gz" else path.open()) as f:
        return list(csv.DictReader(f))
def xyz(rows):
    return np.array([[int(r[a]) for a in "xyz"] for r in rows])/8192

records=[]
with tempfile.TemporaryDirectory() as tmp:
    for run,path,anchor,slot in [("shelf",base/"S22B/cube.csv.gz",37.020336,1),("pickup",base.parent/"R5/cube.csv.gz",39.980848,0)]:
        raw=read(path)
        start=next(i for i,r in enumerate(raw) if float(r["sec"])==anchor and int(r["slot"])==slot)
        obs=xyz(raw[start+2:start+5])
        pattern=np.linalg.norm(xyz(raw[start-1:start+3]),axis=1)<.05
        for delay in range(5):
            dst=Path(tmp)/"packet.csv"
            env=dict(os.environ,VECTOR_PACKET_CSV=str(dst),VECTOR_RELEASE_SENSOR_DELAY_MS=str(delay))
            subprocess.run(["node","browser_impact_slip.mjs",run,"--rotation-sweep","--camera-midpoint","--clearance-sweep"],cwd=base,env=env,check=True)
            wave=read(dst)
            for row in read(Path(str(dst)+".travel.csv")):
                h,phase=float(row["gap_mm"]),int(row["phase_ms"])
                sim=xyz([r for r in wave if float(r["gap_mm"])==h and int(r["phase_ms"])==phase])
                hits=[j for j in range(slot,len(sim)-4,3) if np.max(np.linalg.norm(sim[j:j+2],axis=1))<.05]
                # Use the earliest pair if a longer free flight gives multiple candidates.
                err=np.sqrt(np.mean((sim[hits[0]+2:hits[0]+5]-obs)**2)) if hits else np.nan
                exact=[i for i in hits if i>0 and np.array_equal(np.linalg.norm(sim[i-1:i+3],axis=1)<.05,pattern)]
                exact_err=np.sqrt(np.mean((sim[exact[0]+2:exact[0]+5]-obs)**2)) if exact else np.nan
                records.append([run,h,(phase-delay)%30,float(row["horizontal_mm"]),len(hits),err,len(exact),exact_err])
with (here/"clearance.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("run gap_mm phase_ms travel_mm eligible_pairs impact_rmse_g four_slot_matches four_slot_rmse_g".split())
    w.writerows(records)
fig,axes=plt.subplots(1,3,figsize=(11,3.8),layout="constrained")
for run in ("shelf","pickup"):
    summary=[]
    for h in sorted(set(r[1] for r in records)):
        group=[r for r in records if r[0]==run and r[1]==h]
        assert sorted(r[2] for r in group)==list(range(30))
        near=[r[5] for r in group if r[4]]
        full=[r[7] for r in group if r[6]]
        print(run,h,"four-slot",len(full),np.median(full) if full else None)
        summary.append([h,len(near),np.mean([r[3] for r in group]),np.median(near) if near else np.nan])
    vals=np.array(summary).T
    print(run,np.round(vals.T,3))
    for ax,i in zip(axes,(1,2,3)):
        ax.plot(vals[0],vals[i],"o-",label=run)
        ax.set_xlabel("Clearance (mm)")
for ax,label in zip(axes,("Matching phases / 30","Travel (mm)","Median qualifying XYZ RMSE (g)")): ax.set_ylabel(label)
axes[1].axhspan(11.3,12.1,color="gray",alpha=.2,label="Shelf camera")
axes[1].legend()
fig.savefig(here/"clearance.png",dpi=160)
