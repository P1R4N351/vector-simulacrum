"""Compare retained XYZ and the independent counter using identical packet windows."""
from pathlib import Path
import csv, gzip, io, subprocess
from collections import defaultdict
import numpy as np
import matplotlib.pyplot as plt

out=Path(__file__).resolve().parent
base=out.parent
root=next(p for p in out.parents if (p/".git").exists())
def load(path):
    raw=path.read_bytes() if path.exists() else subprocess.check_output(["git","show","HEAD:"+str(path.relative_to(root))],cwd=root)
    return list(csv.DictReader(io.StringIO(gzip.decompress(raw).decode())))

def features(rows, start, slot, counter):
    window=rows[start:start+12]
    assert len(window)==12 and [int(r["slot"]) for r in window]==[0,1,2]*4
    counts=np.array([int(r[counter]) for r in window]).reshape(4,3)
    assert np.all(counts==counts[:,0,None])
    trajectory=(counts[:,0]-counts[0,0])%256
    xyz=np.array([[int(r[a]) for a in "xyz"] for r in window])/8192
    return trajectory,xyz[slot+2:slot+5]

groups=defaultdict(list)
for row in load(base/"packets.csv.gz"):
    site=tuple(int(row[f"chip_{a}_mm"]) for a in "xyz")
    groups[row["run"],site,int(row["phase_ms"])].append(row)
fig,axes=plt.subplots(2,2,figsize=(9,6),layout="constrained")
scores=[]
for ax,(run,source,t,slot) in zip(axes,[
        ("shelf",base.parent/"S22B/cube.csv.gz",37.020336,1),
        ("pickup",base.parents[1]/"R5/cube.csv.gz",39.980848,0)]):
    obs=load(source)
    i=next(i for i,r in enumerate(obs) if float(r["sec"])==t and int(r["slot"])==0)
    measured,impact=features(obs,i,slot,"tap")
    n=0
    for (kind,site,phase),rows in groups.items():
        if kind!=run: continue
        xyz=np.array([[int(r[a]) for a in "xyz"] for r in rows])/8192
        match=[j for j in range(slot,len(xyz)-1,3) if np.max(np.linalg.norm(xyz[j:j+2],axis=1))<.05]
        if not match: continue
        assert len(match)==1
        seq,forces=features(rows,match[0]-slot,slot,"taps")
        err=np.sqrt(np.mean((impact-forces)**2))
        scores.append([run,*site,phase,err,*seq,int(np.array_equal(seq,measured))])
        ax[0].plot(range(4),seq,color="#0072b2",alpha=.15)
        ax[1].plot(range(3),np.linalg.norm(forces,axis=1),color="#0072b2",alpha=.15)
        n+=1
    ax[0].plot(range(4),measured,"o--",color="black",label="Physical")
    ax[1].plot(range(3),np.linalg.norm(impact,axis=1),"o--",color="black",label="Physical")
    ax[0].set(title=f"{run} · tap counter",xlabel="Packet since low-force pair",ylabel="Increment from first packet",xticks=range(4))
    ax[1].set(title=f"{run} · impact magnitude",xlabel="Slot after low-force pair",ylabel="Specific force (g)",xticks=range(3))
    ax[1].plot([],[],color="#0072b2",label="Simulation"); ax[1].legend()
    rs=[r for r in scores if r[0]==run]
    print(run,"physical",measured,"cases",n,"exact",sum(r[-1] for r in rs),"best XYZ",min(r[5] for r in rs),"center",[(r[4],r[5],r[-1]) for r in rs if r[1:4]==[0,0,0]])
fig.savefig(out/"comparison.png",dpi=160)
with (out/"scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("release x_mm y_mm z_mm phase_ms xyz_rmse_g tap0 tap1 tap2 tap3 exact_tap_sequence".split())
    w.writerows(scores)
