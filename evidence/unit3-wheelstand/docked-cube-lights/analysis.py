import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
here=Path(__file__).resolve().parent
with (here/"robot.csv").open() as f: rows=list(csv.DictReader(f))
cube=np.genfromtxt(here/"cube.csv",names=True,delimiter=",")
axes=np.stack([cube[k+str(j)] for j in range(3) for k in "xyz"],axis=1).reshape(-1,3,3)/8192
mag=np.linalg.norm(axes,axis=2).mean(axis=1)*1000
states=[r for r in rows if r["kind"]=="state"]
times=np.array([float(r["sec"]) for r in states])
head=np.rad2deg([float(r["a"]) for r in states])
fig,(a,b)=plt.subplots(2,1,figsize=(9,4.5),layout="constrained",sharex=True)
a.plot(times,head);b.scatter(cube["sec"],mag,s=2)
for lo,hi in zip([r for r in rows if r["kind"]=="start"],[r for r in rows if r["kind"]=="end"],strict=True):
 start,end=float(lo["sec"]),float(hi["sec"])
 mask=(cube["sec"]>=start)&(cube["sec"]<end)
 print(lo["a"],lo["b"],mask.sum(),round(mag[mask].mean(),2),round(mag[mask].std(ddof=1),2),round(np.median(head[(times>=start)&(times<end)]),1))
 for ax in (a,b):ax.axvspan(start,end,color="green" if lo["b"]=="1" else "gray",alpha=.16)
a.set(ylabel="Head angle (°)",title="Docked cube trial · green and gray show commanded green and off intervals")
b.set(xlabel="Recording time (s)",ylabel="Cube magnitude (mg)",xlim=(cube["sec"][0]-2,cube["sec"][-1]+2))
fig.savefig(here/"docked-cube.png",dpi=160)
print("total",len(cube),"taps",np.unique(cube["taps"]),"observations",sum(r["kind"]=="obs" for r in rows),"max wheel",max(abs(float(r[k])) for r in states for k in ("c","d")))
