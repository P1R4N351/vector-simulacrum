"""Sweep the chip clock on the 1 ms solver grid, keeping release mechanics fixed."""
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
def rows(path):
    with (gzip.open(path,"rt") if path.suffix==".gz" else path.open()) as f:
        return list(csv.DictReader(f))

def xyz(records):
    return np.array([[int(r[k]) for k in "xyz"] for r in records])/8192

records=[]
fig,axs=plt.subplots(2,1,figsize=(9,6),layout="constrained",sharex=True)
with tempfile.TemporaryDirectory() as tmp:
    for ax,(run,source,anchor,slot) in zip(axs,[
            ("shelf",base/"S22B/cube.csv.gz",37.020336,1),
            ("pickup",base.parent/"R5/cube.csv.gz",39.980848,0)]):
        raw=rows(source)
        ix=next(i for i,r in enumerate(raw) if float(r["sec"])==anchor and int(r["slot"])==slot)
        target=xyz(raw[ix+2:ix+5])
        for pad in (8,12):
            scores={}
            for delay in range(5):
                path=Path(tmp)/"wave.csv"
                env=dict(os.environ,VECTOR_PACKET_CSV=str(path),VECTOR_RELEASE_SENSOR_DELAY_MS=str(delay),VECTOR_RELEASE_PAD_MS=str(pad))
                subprocess.run(["node","browser_impact_slip.mjs",run,"--rotation-sweep","--camera-midpoint"],cwd=base,env=env,check=True)
                wave=rows(path)
                for travel in rows(Path(str(path)+".travel.csv")):
                    phase=int(travel["phase_ms"])
                    data=xyz([r for r in wave if int(r["phase_ms"])==phase])
                    offsets=[i for i in range(slot,len(data)-4,3) if max(np.linalg.norm(data[i:i+2],axis=1))<.05]
                    assert len(offsets)<=1
                    rmse=np.nan
                    if offsets:
                        i=offsets[0]
                        rmse=np.sqrt(np.mean((data[i+2:i+5]-target)**2))
                    key=(phase-delay)%30
                    assert key not in scores
                    scores[key]=rmse
                    records.append([run,pad,key,phase,delay,float(travel["horizontal_mm"]),rmse])
            values=np.array([scores[i] for i in range(30)])
            ax.plot(range(30),values,"o-",ms=4,label=f"{pad} ms pad")
            print(run,pad,"qualifying",sum(np.isfinite(values)),"best phase",np.nanargmin(values),"best/median",np.nanmin(values),np.nanmedian(values))
        ax.set(title=run,ylabel="XYZ impact RMSE (g)")
        ax.legend()
axs[-1].set_xlabel("Chip clock phase at release (ms)")
fig.savefig(here/"clock.png",dpi=160)
with (here/"clock.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("run pad_ms phase_ms warmup_phase_ms sensor_delay_ms travel_mm xyz_rmse_g".split())
    w.writerows(records)
for run in ("shelf","pickup"):
    a,b=[np.array([r[-1] for r in records if r[:2]==[run,pad]]) for pad in (8,12)]
    common=np.isfinite(a+b)
    print(run,"paired",sum(common),"improved",sum(b[common]<a[common]),"median paired delta",np.median((b-a)[common]))
