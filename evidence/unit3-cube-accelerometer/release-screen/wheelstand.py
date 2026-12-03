"""Align cube impact packets to bracketing robot reports on the host receipt clock."""
import csv
import gzip
import io
import subprocess
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
root=here.parents[2]
def read(run,name):
    path=f"evidence/unit3-wheelstand/{run}/{name}"
    b=subprocess.check_output(["git","show","HEAD:"+path],cwd=root)
    return list(csv.DictReader(io.StringIO((gzip.decompress(b) if name.endswith(".gz") else b).decode())))

fig,axs=plt.subplots(4,2,figsize=(11,8),sharex="col",layout="constrained")
out=[]
for col,run in enumerate(("W4","W8")):
    events=read(run,"actions.csv")
    start=next(float(r["sec"]) for r in events if r["kind"]=="begin" and r["action"]=="pop_a_wheelie")
    robot=read(run,"state.csv.gz")
    cube=read(run,"cube.csv.gz")
    def array(rows,key): return np.array([float(r[key]) for r in rows])
    t=array(robot,"sec")-start
    c=array(cube,"sec")-start
    lift=array(robot,"lift")
    wheels=np.array([array(robot,key) for key in ("left","right")])
    pitch=np.rad2deg(array(robot,"pitch"))
    gyro=np.rad2deg(array(robot,"gy"))
    mag=np.linalg.norm([array(cube,k) for k in "xyz"],axis=0)/8192
    # Use the same observable gates in both recordings; exclude ambiguous transition intervals.
    high=np.flatnonzero((t>=0)&(lift>=80))[0]
    down=np.flatnonzero((t>t[high])&(lift<75))[0]
    stop=min(t[-1],c[-1],4.6)
    assert 0<t[high-1]<t[down-1]<stop
    a=axs[:,col]
    mask=(t>=0)&(t<=stop)
    cm=(c>=0)&(c<=stop)
    a[0].plot(c[cm],mag[cm],".",ms=2,color="#006c91")
    a[1].plot(t[mask],lift[mask],".-",ms=2)
    a[2].plot(t[mask],wheels[0,mask],label="Left")
    a[2].plot(t[mask],wheels[1,mask],"--",label="Right")
    a[3].plot(t[mask],pitch[mask],".-",ms=2)
    a[0].set_title(run)
    a[2].legend()
    for phase,window in [("before_high",(c>=0)&(c<t[high-1])),("elevated",(c>=t[high])&(c<t[down-1])),("lowering_and_after",(c>=t[down])&(c<=stop)),("whole",cm)]:
        ids=np.flatnonzero(window)
        if len(ids)==0: continue
        i=ids[np.argmax(mag[ids])]
        j=np.searchsorted(t,c[i])
        assert 0<j<len(t)
        out.append([run,phase,c[i],mag[i],t[j-1],t[j],lift[j-1],lift[j],*wheels[:,j-1],*wheels[:,j],pitch[j-1],pitch[j],gyro[j-1],gyro[j]])
        if phase=="whole":
            for ax in a: ax.axvline(c[i],ls=":",color="#ca4d00")
    for ax in a: ax.axvspan(t[high],t[down-1],color="grey",alpha=.1)
    a[-1].set_xlabel("Seconds from wheelstand command")
for ax,label in zip(axs[:,0],("Cube magnitude (g)","Lift (mm)","Wheel speeds (mm/s)","Chassis pitch (deg)")): ax.set_ylabel(label)
fig.savefig(here/"wheelstand.png",dpi=160)
with (here/"wheelstand.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("run phase peak_receipt_s peak_g previous_s next_s lift_before_mm lift_after_mm left_before right_before left_after right_after pitch_before_deg pitch_after_deg gyro_y_before_deg_s gyro_y_after_deg_s".split())
    w.writerows(out)
for r in out: print(r[:2],np.round(r[2:8],3))
