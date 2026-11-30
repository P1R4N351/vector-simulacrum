"""Align the image-plane corner path and the lift encoder on the archived R5 clock."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

here = Path(__file__).resolve().parent
dots = np.genfromtxt(here/"red-light.csv", names=True, delimiter=",")
robot = np.genfromtxt(here.parent/"state.csv.gz", names=True, delimiter=",")
window = robot[(robot["sec"]>=39.4)&(robot["sec"]<=40.31)]
h0 = np.median(window["lift"][window["sec"]<=39.76])
hf = np.median(window["lift"][window["sec"]>=40.01])
lift = (h0-window["lift"])/(h0-hf)
fig, (time_ax,path_ax) = plt.subplots(1,2,figsize=(10,4.4),layout="constrained")
time_ax.plot(window["sec"],100*lift,"k.-",label="Lift descent")
rows=[]
for cut in (55,75):
    d=dots[dots["color_threshold"]==cut]
    xy=np.column_stack([d["x_px"],d["y_px"]])
    origin=np.median(xy[d["frame"]<=348],axis=0)
    end=np.median(xy[(d["frame"]>=354)&(d["frame"]<=357)],axis=0)
    chord=end-origin
    progress=(xy-origin)@chord/(chord@chord)
    cross=(xy-origin)@np.array([-chord[1],chord[0]])/np.linalg.norm(chord)
    time_ax.plot(d["sec"],100*progress,"o",ms=3,label=f"Corner · threshold {cut}")
    path_ax.plot(xy[:,0],xy[:,1],".-",label=f"Threshold {cut}")
    path_ax.plot(*np.stack([origin,end]).T,":",color="gray")
    for r,p,q in zip(d,progress,cross):
        frac=np.interp(r["sec"],window["sec"],lift)
        rows.append([cut,int(r["frame"]),r["sec"],p,frac,q])
    if cut==75:
        for frame,offset in [(349,(0,6)),(351,(0,7)),(352,(-12,-13)),(354,(0,-13))]:
            point=xy[d["frame"]==frame][0]
            path_ax.annotate(str(frame),point,xytext=offset,textcoords="offset points")
time_ax.axvline(dots["sec"][dots["frame"]==352][0],ls=":",color="gray",label="First visible fork gap")
time_ax.set(xlabel="Registered recording time (s)",ylabel="Progress toward settled endpoint (%)")
path_ax.set(xlabel="Image x (px)",ylabel="Image y (px)",aspect="equal")
path_ax.invert_yaxis()
time_ax.legend(fontsize=8)
path_ax.legend(fontsize=8)
fig.savefig(here/"descent.png",dpi=160)
with (here/"descent.csv").open("w") as stream:
    w=csv.writer(stream,lineterminator="\n")
    w.writerow(["threshold","frame","sec","corner_chord_fraction","lift_fraction_interpolated","cross_track_px"])
    w.writerows(rows)
