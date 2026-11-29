"""Score actual horizontal release-direction changes under the shelf travel constraint."""
import csv
import gzip
from pathlib import Path
from collections import defaultdict
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
with gzip.open(here/"azimuth-packets.csv.gz","rt") as f:
    cases=defaultdict(list)
    for r in csv.DictReader(f):
        cases[r["run"],int(r["angle"]),int(r["phase_ms"])].append(
            [int(r[a]) for a in ("slot","x","y","z")])
with (here/"azimuth-travel.csv").open() as f:
    dist={(r["run"],int(r["angle"]),int(r["phase_ms"])):float(r["horizontal_mm"]) for r in csv.DictReader(f)}
assert len(cases)==len(dist)==96
with (here/"../../release-translation.csv").open() as f:
    camera=[float(r["shelf_norm_mm"]) for r in csv.DictReader(f) if r["branch"]=="0"]
fits={}
refs={}
matched={}
for run,path,stamp,slot in [("shelf","../../S22B/cube.csv.gz",37.020336,1),("pickup","../../../R5/cube.csv.gz",39.980848,0)]:
    with gzip.open(here/path,"rt") as f: data=list(csv.DictReader(f))
    idx=next(i for i,r in enumerate(data) if float(r["sec"])==stamp and int(r["slot"])==slot)
    refs[run]=ref=np.array([[int(r[a]) for a in "xyz"] for r in data[idx:idx+5]])/8192
    for key,rows in cases.items():
        if key[0]!=run: continue
        a=np.asarray(rows)
        assert np.all(a[:,0]==np.arange(len(a))%3)
        xyz=a[:,1:]/8192
        windows=[xyz[i:i+5] for i in range(slot,len(a)-4,3)
                 if max(np.linalg.norm(xyz[i:i+2],axis=1))<.05]
        assert len(windows)<=1
        if windows:
            matched[key]=windows[0]
            fits[key]=np.sqrt(np.mean((ref[2:]-windows[0][2:])**2))
def camera_ok(k):
    return min(camera)<=dist[k]<=max(camera)
def best(keys):
    return min(keys,key=fits.get)
selected=best(k for k in fits if k[0]=="shelf" and camera_ok(k))
print("shelf camera-compatible fit",selected,dist[selected],fits[selected])
with (here/"azimuth-scores.csv").open("w") as f:
    writer=csv.writer(f,lineterminator="\n")
    writer.writerow(("run","azimuth_deg","phase_ms","horizontal_mm","impact_rmse_g"))
    for k in sorted(cases): writer.writerow([*k,dist[k],fits.get(k,"")])
fig,axes=plt.subplots(2,3,figsize=(10,5.7),sharex=True,sharey=True,layout="constrained")
for axrow,run in zip(axes,refs):
    kk=[k for k in fits if k[0]==run]
    zero=best(k for k in kk if k[1]==0)
    frozen=best(k for k in kk if k[1]==selected[1])
    any_angle=best(kk)
    print(run,"baseline",zero,fits[zero],"selected",frozen,fits[frozen],
          "any",any_angle,fits[any_angle],dist[any_angle],"qualified",len(kk),
          "fixed phase",fits.get((run,*selected[1:])), "compatible angles",sorted({k[1] for k in kk if camera_ok(k)}))
    for j,ax in enumerate(axrow):
        for v,style,label in [(refs[run],"ko-","Physical"),(matched[zero],"C0.--","Original direction"),
                               (matched[frozen],"C3.:","Shelf-selected direction")]:
            ax.plot(range(1,6),v[:,j],style,label=label)
        ax.set_title(f"{run.capitalize()} · {'XYZ'[j]}")
        ax.set_xticks(range(1,6))
    axrow[0].set_ylabel("Acceleration (g)")
axes[0,0].legend(fontsize=7)
for ax in axes[-1]: ax.set_xlabel("Sample slot")
fig.savefig(here/"azimuth.png",dpi=150)
