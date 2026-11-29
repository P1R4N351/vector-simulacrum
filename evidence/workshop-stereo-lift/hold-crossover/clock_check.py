"""Remove variable camera delivery delay without tuning on held-out fork motion."""
import csv
import runpy
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path
import os
os.chdir(Path(__file__).resolve().parent)
# Use the same video, landmarks, patch scoring, and encoder endpoint definitions.
d=runpy.run_path("analyze.py")
cam, starts, frames, shift = (d[k] for k in ("cam","starts","frames","shift"))
driver=np.genfromtxt("driver-relative.csv",delimiter=",",names=True)
cam_rows=d["read"]("camera.csv")
assert np.array_equal(driver["index"],[int(r["index"]) for r in cam_rows])
ds=driver["driver_s_from_first_frame"]
cal=cam<starts[8]
offset=np.median((cam-ds)[cal])
fixed=ds+offset
assert np.all(np.diff(fixed)>0)
summ=d["read"]("summary.csv")
results=[]
for n,(start,row) in enumerate(zip(starts,summ),1):
    trough=start+float(row["trough_s"])
    ready=start+float(row["first_flag_s"])
    ref=frames[np.argmin(abs(cam-ready-.2))]
    for name,clock in [("receipt",cam),("driver",fixed)]:
        j,k=[int(np.argmin(abs(clock-t))) for t in (trough,ready)]
        a=[shift(ref,frames[j],x,64) for x in (209,295)]
        b=[shift(ref,frames[k],x,64) for x in (209,295)]
        rises=[p[0]-q[0] for p,q in zip(a,b)]
        results.append([n,name,int(driver["index"][j]),int(driver["index"][k]),*rises,min(v[1] for v in a+b),float(row["encoder_recovery_mm"])])
with open("clock-endpoints.csv","w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["lower","clock","trough_frame","ready_frame","left_rise_px","right_rise_px","minimum_corr","encoder_rise_mm"])
    w.writerows(results)
fig,(ax,b)=plt.subplots(2,1,figsize=(9,6),layout="constrained")
ax.plot(cam,1000*(cam-fixed),lw=.9)
ax.axvline(starts[8],ls="--",color="gray")
ax.set(xlabel="Camera receipt time from first command (s)",ylabel="Receipt minus aligned driver (ms)")
r=summ[-1]
ref=frames[np.argmin(abs(cam-starts[-1]-float(r["first_flag_s"])-.2))]
idx=np.flatnonzero((fixed>starts[-1]+.5)&(fixed<starts[-1]+1.5))
y=[-shift(ref,frames[i],295,64)[0] for i in idx]
for clock,label in [(cam,"Receipt"),(fixed,"Driver")]:
    b.plot(clock[idx]-starts[-1],y,'.-',label=label)
for key,ls in [("trough_s",":"),("first_flag_s","--")]:
    b.axvline(float(r[key]),color="black",ls=ls,label=key)
b.set(xlabel="Seconds since lower 16 command",ylabel="Right fork rise vs settled (px)")
b.legend()
fig.savefig("clock-check.png",dpi=150)
print(results[-2:])
for clock in ("receipt","driver"):
    subset=[r for r in results if r[0]>8 and r[1]==clock and r[-1]>.3]
    print(clock,len(subset),sum(min(r[4:6])>.5 and r[6]>=.85 for r in subset))
