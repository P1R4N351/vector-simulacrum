"""Fit mean height error in command time, then score each previously unseen lower."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
grid=np.arange(0,1.501,.025)

def rows(path):
    with path.open() as src:
        return list(csv.DictReader(src))

def collect(folder):
    robot=rows(folder/"sdk.csv")
    sim=rows(folder/"replay.csv")
    states=[r for r in robot if r["event"]=="state"]
    t=np.array([float(r["relative_s"]) for r in states])
    assert np.allclose(t,[float(r["s"]) for r in sim])
    physical=np.array([float(r["lift_mm"]) for r in states])
    pred=np.array([float(r["lift_mm"]) for r in sim])
    cmd=[r for r in robot if r["event"]=="command"]
    done=[r for r in robot if r["event"]=="done"]
    outcomes=rows(folder/"summary.csv")
    result=[]
    for i in range(1,len(cmd),2):
        assert cmd[i-1]["target"]=="64" and cmd[i]["target"]=="52"
        start=float(cmd[i]["relative_s"])
        # All sessions have at least 0.5s of programmed rest before the next move/cleanup.
        stop=min(float(done[i]["relative_s"])+.5,start+1.5)
        mask=(t>=start)&(t<=stop)
        times=t[mask]-start
        result.append((times,physical[mask],pred[mask],float(outcomes[i//2]["encoder_recovery_mm"])))
    return result

train=sum((collect(base.parent/name) for name in ("recovery","recovery-repeat")),[])
assert len(train)==12
errors=np.array([np.interp(grid,t,p-s,left=np.nan,right=np.nan) for t,p,s,_ in train])
# Start at zero. Every later knot uses only trials that bracket its time.
mean=np.array([np.nanmean(col) if np.any(np.isfinite(col)) else 0 for col in errors.T])
mean[0]=0
with (base/"residual-profile.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n");w.writerow(["time_s","correction_mm","training_moves"])
    w.writerows(zip(grid,mean,np.isfinite(errors).sum(axis=0)))
test=collect(base)
assert len(test)==16
fig,axes=plt.subplots(2,2,figsize=(11,7),layout="constrained")
axes[0,0].plot(grid,errors.T,color="gray",alpha=.35)
axes[0,0].plot(grid,mean,color="black",lw=2)
axes[0,0].set(title="Twelve earlier lowers",xlabel="Seconds after command",ylabel="Physical − simulated height (mm)")
out=[]
for n,(t,p,s,rise) in enumerate(test,1):
    adjusted=s+np.interp(t,grid,mean)
    rms=lambda x: np.sqrt(np.mean(x*x))
    out.append([n,rise,len(t),rms(s-p),rms(adjusted-p),p.min(),s.min(),adjusted.min()])
    ax=axes[1,int(rise==0)]
    ax.plot(t,adjusted-p,color="tab:orange",alpha=.45)
    ax.plot(t,s-p,color="tab:blue",alpha=.3)
with (base/"residual-test.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["lower","physical_rise_mm","samples","baseline_rmse_mm","corrected_rmse_mm","physical_min_mm","baseline_min_mm","corrected_min_mm"])
    w.writerows(out)
a=np.array(out)
for ax,title in zip(axes[1],["Held-out rebound moves","Held-out moves without rebound"]):
    ax.set(title=title,xlabel="Seconds after command",ylabel="Predicted − measured height (mm)")
    ax.axhline(0,color="black",lw=.6)
    for c,l in [("tab:orange","Corrected"),("tab:blue","Canonical")]:ax.plot([],[],color=c,label=l)
    ax.legend()
for label,q in [("Rebound",a[:,1]>0),("No rebound",a[:,1]==0)]:
    axes[0,1].scatter(a[q,3],a[q,4],label=label)
axes[0,1].plot([0,4],[0,4],color="gray",ls="--")
axes[0,1].set(xlabel="Canonical RMSE (mm)",ylabel="Corrected RMSE (mm)",title="Sixteen held-out lowers")
axes[0,1].legend()
fig.savefig(base/"residual-test.png",dpi=150)
for group in [a,a[a[:,1]>0],a[a[:,1]==0]]:
    print(len(group),group[:,3:5].mean(axis=0),sum(group[:,4]<group[:,3]),np.abs(group[:,6:]-group[:,5,None]).mean(axis=0))
