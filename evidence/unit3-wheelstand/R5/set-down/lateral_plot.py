"""Show actual lateral positions at release and time until the cube hit the floor."""
import csv
from collections import Counter
from pathlib import Path
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
fig,axes=plt.subplots(1,2,figsize=(9,4),layout="constrained",sharex=True,sharey=True)
for ax,step in zip(axes,("1","0.5")):
    with (here/f"lateral-{step}ms.csv").open() as f:
        rows=list(csv.DictReader(f))
    for tag in sorted({r["first_contact_body"] for r in rows}):
        cases=[r for r in rows if r["first_contact_body"]==tag]
        ax.scatter([float(r["release_y_mm"]) for r in cases],
                   [1000*float(r["first_floor_s"]) for r in cases],label=tag or "No contact",s=12,alpha=.6)
    ax.axhline(350,color="black",ls=":",label="Recorded hold")
    ax.set(title=f"{step} ms solver step",xlabel="Lateral cube center at release (mm)")
    print(step,Counter(r["first_contact_body"] for r in rows), "release offset range",
          min(abs(float(r["release_y_mm"])) for r in rows),max(abs(float(r["release_y_mm"])) for r in rows))
axes[0].set_ylabel("Time until shelf contact (ms)")
axes[0].legend(fontsize=8)
fig.savefig(here/"lateral-seat.png",dpi=160)
