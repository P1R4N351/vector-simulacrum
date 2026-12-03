import csv
from pathlib import Path
import matplotlib.pyplot as plt

out=Path(__file__).resolve().parent
with (out/"history.csv").open() as f:
    rows=list(csv.DictReader(f))
fig,axes=plt.subplots(2,1,figsize=(8,5),layout="constrained")
for ax,run in zip(axes,("shelf","pickup")):
    for i,phase in enumerate(sorted({int(r["phase_ms"]) for r in rows if r["release"]==run})):
        group=[r for r in rows if r["release"]==run and int(r["phase_ms"])==phase]
        for match,color in [(0,"#c4c4c4"),(1,"#0072b2")]:
            xs=[2*int(r["initial_refractory_frames"]) for r in group if int(r["matched"])==match]
            ax.scatter(xs,[i]*len(xs),s=22,c=color,label=("Mismatch","Match")[match] if i==0 else None)
    ax.set(yticks=[0,1],yticklabels=["10 ms","15 ms"] if run=="shelf" else ["0 ms","5 ms"],title=run,ylabel="Packet phase",ylim=(-.7,1.7))
    ax.legend(loc="upper right",ncol=2)
axes[-1].set_xlabel("Assumed tap suppression remaining at release (ms)")
fig.savefig(out/"history.png",dpi=160)
