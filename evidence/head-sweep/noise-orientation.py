"""Test whether pitch-axis motion predicts covariance at unseen shelf headings."""
from collections import defaultdict
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
windows = defaultdict(list)
with (root / "samples.csv").open() as stream:
    for row in csv.DictReader(stream):
        g = [float(row[k+"_rad_s"]) for k in ("gx","gy","gz")]
        if (row["block"] == "B0setup" or not row["block"].startswith(("A","B"))
                or float(row["wl_mm_s"]) or float(row["wr_mm_s"])
                or np.linalg.norm(g) >= .05):
            continue
        windows[row["block"], int(row["visit"]), int(row["target_deg"])].append(row)

keys, covs, directions, counts = [], [], [], []
for key, rows in windows.items():
    a = np.array([[float(row[k+"_mm_s2"])/9.80665 for k in ("ax","az")] for row in rows])
    changes = np.r_[True,np.any(np.diff(a,axis=0)!=0,axis=1)]
    a = a[changes]
    if len(a)<5:
        continue
    # First-order gravity change for unit angular displacement about the head pitch axis.
    x,z = a.mean(axis=0)
    tangent = np.array([z,-x])/np.hypot(x,z)
    directions.append(np.outer(tangent,tangent))
    covs.append(np.cov(a.T))
    keys.append(key)
    counts.append(len(a))
c = np.asarray(covs)
p = np.asarray(directions)
train = np.array([block.startswith("B") for block,_,_ in keys])
side = np.array([block.startswith("A90") for block,_,_ in keys])
fixed = c[train].mean(axis=0)
centered = p[train]-p[train].mean(axis=0)
k = max(0.,np.sum(centered*(c[train]-fixed))/np.sum(centered**2))
# Constrain inferred sensor-frame covariance to be positive semidefinite.
avgp = p[train].mean(axis=0)
eig, vec = np.linalg.eigh(fixed)
inv = (vec / np.sqrt(eig)) @ vec.T
k = min(k,1/np.linalg.eigvalsh(inv@avgp@inv).max())
predictions = {"Fixed":np.broadcast_to(fixed,c.shape), "Fixed + pitch":fixed+k*(p-avgp)}
scores = []
fig, axes = plt.subplots(1,3,figsize=(10,3.6),sharey=True,layout="constrained")
for ax,(label,mask) in zip(axes,[("Fit B",train),("Held-out A 0/180°",~train & ~side),("Held-out A 90°",side)]):
    target = np.array([key[2] for key in keys])
    for name,cs in [("Measured",c),*predictions.items()]:
        theta = np.unique(target[mask])
        ax.plot(theta,[cs[mask & (target==angle),0,1].mean() for angle in theta],"o-",label=name)
        error = cs[mask]-c[mask]
        scores.append([label,name,int(mask.sum()),sum(np.asarray(counts)[mask]),k,
                       np.sqrt(np.mean(error**2)),np.mean(abs(error[:,0,1]))])
    ax.set(title=label,xlabel="Head target (degrees)")
axes[0].set_ylabel("Mean X–Z covariance (mg²)")
axes[0].legend(fontsize=8)
fig.savefig(root/"noise-orientation.png",dpi=150)
with (root/"noise-orientation.csv").open("w") as stream:
    w = csv.writer(stream,lineterminator="\n")
    w.writerow("split model windows samples pitch_variance_mg2 covariance_rmse_mg2 xz_mae_mg2".split())
    w.writerows(scores)
print("fixed covariance",fixed,"pitch variance",k)
for row in scores: print(*row)

# A six-hold median per sweep makes the heading effect visible at each spot.
blocks = sorted({key[0] for key in keys})
fig, (spread, serial) = plt.subplots(2, 1, figsize=(8.5, 5), sharex=True, layout="constrained")
with (root/"noise-by-sweep.csv").open("w") as stream:
    writer = csv.writer(stream,lineterminator="\n")
    writer.writerow(["sweep","holds","median_x_sd_mg","median_x_lag1"])
    for i, block in enumerate(blocks):
        idx = [j for j,key in enumerate(keys) if key[0]==block]
        corr = []
        for j in idx:
            rows = windows[keys[j]]
            v = np.array([[float(r[k+"_mm_s2"]) for k in ("ax","az")] for r in rows])
            x = v[np.r_[True,np.any(np.diff(v,axis=0)!=0,axis=1)],0]
            corr.append(np.corrcoef(x[:-1],x[1:])[0,1])
        std = np.sqrt(c[idx,0,0])
        for ax,values in [(spread,std),(serial,corr)]:
            ax.plot(np.full(len(values),i),values,'.',color='0.65')
            ax.plot(i,np.median(values),'D',color='C0')
        writer.writerow([block,len(idx),np.median(std),np.median(corr)])
spread.set_ylabel("Within-hold X SD (mg)")
serial.set_ylabel("X lag-one correlation")
serial.axhline(0,color=".7",lw=.8)
serial.set_xticks(range(len(blocks)),blocks,rotation=25)
fig.savefig(root/"noise-by-sweep.png",dpi=150)
