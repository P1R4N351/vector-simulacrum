"""Reconstruct sagittal wrist motion relative to a stationary axle from SDK samples."""
import csv
import json
import numpy as np
import matplotlib.pyplot as plt
from replay import captures, here, last_descent, states

repo = here.parents[3]
v = json.loads((repo/"web/public/robot/vector2/model.json").read_text())["values"]
bx, _, bz = v["lift_base_position_mm"]
length = v["lift_arm_length_mm"]
fig, axes = plt.subplots(2, 2, figsize=(9,6), layout="constrained", sharex=True)
scores = []
for col, (run, (folder, zero)) in enumerate(captures.items()):
    rows = [r for r in states(here/folder) if abs(r["sec"]-zero)<.36]
    a, b, encoder = last_descent(rows, zero)
    t = np.array([r["sec"] for r in rows])
    h = np.array([r["lift"] for r in rows])
    tilt = np.array([r["pitch"] for r in rows])
    x = bx + np.sqrt(length**2 - (h-bz)**2)
    first, last = rows.index(a), rows.index(b)
    axes[0,col].set_title(run.capitalize())
    for pivot, px, pz in [("front",0,v["wheel_front_radius_mm"]),
                          ("rear",-v["wheel_base_mm"],v["wheel_rear_radius_mm"])]:
        # Positive SDK pitch rotates the nose upward in the sagittal plane.
        dx, dz = x-px, h-pz
        X = px + np.cos(tilt)*dx - np.sin(tilt)*dz
        Z = pz + np.sin(tilt)*dx + np.cos(tilt)*dz
        dt = t[last]-t[first]
        scores.append([run,pivot,1000*(t[first]-zero),1000*(t[last]-zero),encoder,
                       (X[last]-X[first])/dt,(Z[last]-Z[first])/dt])
        for ax, coord in zip(axes[:,col], (X,Z)):
            ax.plot(1000*(t-zero),coord-coord[first],".-",label=pivot+" axle")
    axes[1,col].plot(1000*(t-zero),h-h[first],":",label="lift encoder")
    for ax in axes[:,col]:
        ax.axvspan(1000*(t[first]-zero),1000*(t[last]-zero),color="gray",alpha=.16)
        ax.axvline(0,color="gray",ls=":")
axes[0,0].set_ylabel("Forward change (mm)")
axes[1,0].set_ylabel("Vertical change (mm)")
axes[1,0].legend()
fig.supxlabel("Time from receipt of low-force packet (ms)")
fig.savefig(here/"wrist.png",dpi=150)
with (here/"wrist.csv").open("w") as f:
    out=csv.writer(f,lineterminator="\n")
    out.writerow(["run","pivot","start_ms","end_ms","encoder_mm_s","wrist_forward_mm_s","wrist_up_mm_s"])
    out.writerows(scores)
