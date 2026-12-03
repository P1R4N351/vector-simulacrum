import csv,sys,hashlib
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
import replay

here=Path(__file__).resolve().parent
def angle(a,b):
    return np.rad2deg(np.arctan2(np.linalg.norm(np.cross(a,b),axis=-1),np.sum(a*b,axis=-1)))
fig,axes=plt.subplots(2,1,figsize=(9,6),layout="constrained",sharex=True)
scores=[]
def score(label,t,slots):
    means=slots.mean(axis=1)
    ref=np.median(means[(t>=.8)&(t<1.25)],axis=0)
    win=(t>=1.3)&(t<=1.65)
    peaks=np.linalg.norm(slots,axis=2).max(axis=1)
    late=means[(t>=1.8)&(t<2.2)]
    center=np.median(late,axis=0)
    scores.append([label,peaks[win].max(),angle(ref,center),np.percentile(angle(center,late),90),np.linalg.norm(slots[win]-ref,axis=2).max()])
    if label in ("Physical","early","feature0 axis0 +2px"):
        mask=(t>=.8)&(t<=2.2)
        for ax,y in zip(axes,(peaks,angle(ref,means))): ax.plot(t[mask],y[mask],".-",ms=3,lw=1,label=label)

tr=replay.Trial("W8")
v=replay.params.values(replay.params.load(model="vector_2"),{"tip_supports_driven":1})
fixture=Path(sys.argv[1])
print("fixture",hashlib.sha256(fixture.read_bytes()).hexdigest())
m=replay.build(v,fixture,expected_fork_parts=int(sys.argv[2]))
m.opt.timestep=v["sim_timestep_ms"]*.001/4
c=tr.cube
score("Physical",c["sec"][::3]-tr.zero,np.stack([c[a] for a in "xyz"],axis=1).reshape(-1,3,3)/8192)
yaw=tr.obs(.625,"yaw")
rot=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
origin=np.array([tr.obs(.625,k) for k in ("x_mm","y_mm")])
for row in csv.DictReader((here/"early-pose.csv").open()):
    tr.cube_xy=origin+rot@np.array([float(row[k]) for k in ("forward_mm","left_mm")])
    tr.cube_yaw=np.deg2rad(float(row["cube_yaw_deg"]))
    sensor=[]
    def keep(r,t):
        if not sensor: sensor.append(r.sensor)
    replay.run(m,v,tr,.625,tr.early,"servo:60",17,on_step=keep)
    msgs=sensor[0].messages
    score(row["estimate"],.625+np.array([t for t,p in msgs]),np.stack([np.frombuffer(p[2:],"<i2").reshape(3,3) for _,p in msgs])/8192)
axes[0].set_ylabel("Packet peak (g)")
axes[1].set_ylabel("Direction from baseline (deg)")
axes[1].set_xlabel("Seconds from wheelstand command")
for ax in axes:
    ax.legend()
    ax.axvspan(1.8,2.2,color="gray",alpha=.13)
fig.savefig(here/"early-settling.png",dpi=160)
with (here/"early-settling.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["pose","peak_g","settled_deg","p90_scatter_deg","peak_departure_g"])
    w.writerows(scores)
print(scores[0],max(scores[1:],key=lambda s:s[1]))
