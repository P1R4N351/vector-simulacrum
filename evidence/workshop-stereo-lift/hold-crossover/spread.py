"""Evaluate the joint law of minimum fork height and time to readiness on a separate session."""
import csv
from pathlib import Path
from itertools import product
import numpy as np
from scipy.spatial.distance import cdist
from scipy.stats import spearmanr
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def outcomes(directory):
    sdk=read(directory/"sdk.csv")
    states=[r for r in sdk if r["event"]=="state"]
    t=np.array([float(r["relative_s"]) for r in states])
    commands=[r for r in sdk if r["event"]=="command"]
    sim=read(directory/"replay.csv")
    assert np.allclose(t,[float(r["s"]) for r in sim])
    observed=[]
    for source in (states,sim):
        values=np.array([float(r["lift_mm"]) for r in source])
        flags=np.array([int(r["in_position"]) for r in source])
        rows=[]
        for i,c in enumerate(commands):
            if c["target"]!="52": continue
            start=float(c["relative_s"])
            stop=float(commands[i+1]["relative_s"]) if i+1<len(commands) else t[-1]+.01
            ix=np.flatnonzero((t>=start)&(t<stop))
            off=np.flatnonzero(flags[ix]==0)[0]
            ready=off+np.flatnonzero(flags[ix][off:]==1)[0]
            rows.append([52-values[ix[off:ready+1]].min(),t[ix[ready]]-start])
        observed.append(np.array(rows))
    return observed

train=np.vstack([outcomes(base.parent/x)[0] for x in ("recovery","recovery-repeat")])
held,canonical=outcomes(base)
assert train.shape==(12,2) and held.shape==canonical.shape==(16,2)
scale=train.std(axis=0,ddof=1)
independent=np.array(list(product(train[:,0],train[:,1])))
def energy(draws,point):
    x=draws/scale
    return np.linalg.norm(x-point/scale,axis=1).mean()-.5*cdist(x,x).mean()
scores=[]
for i,(point,sim) in enumerate(zip(held,canonical),1):
    scores.append([i,*point,*sim,energy(sim[None,:],point),energy(train.mean(axis=0,keepdims=True),point),
                   energy(independent,point),energy(train,point)])
with (base/"spread-scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n");w.writerow(["lower","dip_mm","ready_s","sim_dip_mm","sim_ready_s","canonical_score","mean_score","independent_score","paired_score"]);w.writerows(scores)
fig,ax=plt.subplots(figsize=(7,5),layout="constrained")
for data,label,marker in [(independent,"Independent combinations","."),
                           (train,"Earlier physical pairs","o"),(held,"Held-out physical lowers","x"),
                           (canonical,"Canonical replay","+")]:
    ax.scatter(*data.T,label=label,marker=marker,alpha=.25 if marker=="." else .85)
ax.set(xlabel="Distance below 52 mm by first in-position packet (mm)",ylabel="Time to first in-position packet (s)")
ax.legend()
fig.savefig(base/"spread.png",dpi=160)
print("scales",scale,"spearman",*[spearmanr(a[:,0],a[:,1]).statistic for a in (train,held)])
s=np.array(scores)
print("scores",s[:,5:].mean(axis=0),"paired better than independent",sum(s[:,-1]<s[:,-2]))
print("observed range",train.min(axis=0),train.max(axis=0),"held outside",np.sum((held<train.min(axis=0))|(held>train.max(axis=0)),axis=0))
# Repeat selection of the joint law while dropping one calibration move at a time;
# retain the full training-set units so the reported score changes stay comparable.
gains=[]
for i in range(len(train)):
    subset=np.delete(train,i,axis=0)
    crossed=np.array(list(product(subset[:,0],subset[:,1])))
    gains.append(np.mean([energy(crossed,z)-energy(subset,z) for z in held]))
print("leave-one-calibration-out paired gain",min(gains),max(gains))
for i in (0,8):
    print("held block gain",np.mean(s[i:i+8,-2]-s[i:i+8,-1]))
