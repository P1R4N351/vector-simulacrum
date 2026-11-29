"""Score all 32 moves on measured SDK receipt times."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
def read(name):
    with (base/name).open() as f:
        return list(csv.DictReader(f))
r=read("sdk.csv")
states=[v for v in r if v["event"]=="state"]
cmd=[v for v in r if v["event"]=="command"]
done=[v for v in r if v["event"]=="done"]
sim=read("replay.csv")
returns=read("returns.csv")
assert len(cmd)==len(done)==len(returns)==32
t=np.array([float(v["relative_s"]) for v in states])
assert np.allclose(t,[float(v["s"]) for v in sim]) and all(v["on_dock"]=="1" for v in sim)
height=np.array([[float(v["lift_mm"]) for v in rows] for rows in (states,sim)])
flags=np.array([[int(v["in_position"]) for v in rows] for rows in (states,sim)])
optical={int(r["lower"]):r for r in read("clock-endpoints.csv") if r["clock"]=="driver"}
fig,axes=plt.subplots(2,2,layout="constrained",figsize=(11,7))
allrows=[]
for n,c in enumerate(cmd):
    start=float(c["relative_s"])
    finish=float(done[n]["relative_s"])
    target=int(c["target"])
    assert target==int(returns[n]["target_mm"]) and abs(float(returns[n]["command_s"])-start)<1e-6
    # Stop at the physical return to avoid including uncommanded cleanup after the last lower.
    sel=np.flatnonzero((t>=start)&(t<=finish))
    times=t[sel]-start
    indices=[]
    recovery=[]
    ax=axes[0,int(target==52)]
    for k in range(2):
        fl=flags[k,sel]
        off=np.flatnonzero(fl==0)[0]
        subsequent=np.flatnonzero(fl[off:]==1)
        # A simulated return may lag the physical one. Search until the next recorded command.
        if not len(subsequent):
            ext=np.flatnonzero((t>=start)&(t<(float(cmd[n+1]["relative_s"]) if n+1<len(cmd) else t[-1]+.01)))
            subsequent=np.flatnonzero(flags[k,ext][off:]==1)
            assert len(subsequent)
            active=ext
        else:
            active=sel
        idx=active[off+subsequent[0]]
        indices.append(t[idx]-start)
        motion=height[k,active[off]:idx+1]
        recovery.append(motion[-1]-min(motion) if target==52 else max(motion)-motion[-1])
        ax.plot(times,height[k,sel],color=("steelblue","darkorange")[k],alpha=.3)
    rms=np.mean((height[0,sel]-height[1,sel])**2)**.5
    eye=optical[n//2+1]
    confirmed=(target==52 and recovery[0]>.3 and min(float(eye["left_rise_px"]),float(eye["right_rise_px"]))>.5 and float(eye["minimum_corr"])>=.85)
    crossing=[]
    for k in range(2):
        passed=np.flatnonzero(height[k,sel]<=54) if target==52 else np.flatnonzero(height[k,sel]>=62)
        assert len(passed)
        crossing.append(times[passed[0]])
    allrows.append([n+1,target,*indices,*recovery,rms,finish-start,returns[n]["sim_elapsed_s"],int(confirmed),*crossing])
with (base/"hold-replay-scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["move","target_mm","physical_ready_s","sim_ready_s","physical_recovery_mm","sim_recovery_mm","trajectory_rmse_mm","physical_return_s","sim_return_s","stereo_confirmed_lower","physical_first_within_2mm_s","sim_first_within_2mm_s"])
    w.writerows(allrows)
a=np.array(allrows,dtype=float)
for ax,target in zip(axes[0],(64,52)):
    ax.set(title=f"All 16 moves to {target} mm",xlabel="Seconds after command",ylabel="Lift height (mm)")
    for color,label in [("steelblue","Measured"),("darkorange","Canonical")]: ax.plot([],[],color=color,label=label)
    ax.legend()
lower=a[a[:,1]==52]
for ax,indices,name in zip(axes[1],[(2,3),(4,5)],["First in-position (s)","Recovery from minimum (mm)"]):
    for j,k in enumerate(indices):
        ax.plot(range(1,17),lower[:,k],'.-',color=("steelblue","darkorange")[j])
    ax.set(xlabel="Lower number",ylabel=name)
fig.savefig(base/"hold-replay.png",dpi=150)
for target in (64,52):
    sub=a[a[:,1]==target]
    print(target,"ready mean abs error, signed bias",np.mean(abs(sub[:,2]-sub[:,3])),np.mean(sub[:,3]-sub[:,2]),"within 5%",np.sum(abs(sub[:,3]/sub[:,2]-1)<=.05),"median RMSE",np.median(sub[:,6]),"sim ready range",sub[:,3].min(),sub[:,3].max(),"sim recovery range",sub[:,5].min(),sub[:,5].max())
