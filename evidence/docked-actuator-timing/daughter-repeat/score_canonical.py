"""Fit one receipt-to-command offset on three units and score two held-out robots."""
import csv, sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent))
from analyze import measures
hardware=[r for r in csv.DictReader((here/"moves.csv").open()) if r["source"]=="robot"]
def score(prefix):
    inputs={u:np.genfromtxt(here/f"{prefix}-{u}.csv",delimiter=",",names=True) for u in sorted({r["unit"] for r in hardware})}
    scores=[]
    for r in hardware:
        u,j,d=r["unit"],r["joint"],r["direction"]
        trace=inputs[u]
        t=trace["t"]-float(r["command_s"])
        use=(t>=-.30)&(t<=1.53)
        if not np.all(trace["on_dock"][use]):raise ValueError(f"{u}: lost simulated contact")
        start,width,span,duration=measures(t[use],trace[j][use],trace["pitch_speed"][use],j,1 if d=="up" else -1)
        if not np.isfinite([start,width,span,duration]).all():raise ValueError(f"{u}: unresolved {j} {d}")
        scores.append([u,j,d,float(r["command_s"]),float(r["onset_ms"]),1000*start,float(r["travel10_90_ms"]),1000*duration])
    return scores
baseline=score("canonical")
train=["unit1","unit2","unit3"]
offset=round(np.median([np.median([r[4]-r[5] for r in baseline if r[0]==u]) for u in train])/5)*5
if sys.argv[1:]==["--fit"]:
    print(offset)
    sys.exit()
lift_offset=round(np.median([np.median([r[4]-r[5] for r in baseline if r[0]==u and r[1]=="lift"]) for u in train])/5)*5
if sys.argv[1:]==["--fit-lift"]:
    print(lift_offset)
    sys.exit()
candidate=score("offset")
lift_only=score("liftOnly")
with (here/"canonical-scores.csv").open("w") as f:
    w=csv.writer(f); w.writerow("unit joint direction command_s observed_onset_ms canonical_onset_ms observed_travel_ms canonical_travel_ms offset_onset_ms offset_travel_ms lift_only_onset_ms lift_only_travel_ms".split())
    for a,b,c in zip(baseline,candidate,lift_only):w.writerow(a+[b[5],b[7],c[5],c[7]])
fig,axes=plt.subplots(1,2,figsize=(11,4.8),layout="constrained",sharey=True)
for ax,k,title in zip(axes,[5,7],["Command to first motion","10–90% travel"]):
    for i,(u,j,d) in enumerate((u,j,d) for u in ["unit4","unit5"] for j in ["head","lift"] for d in ["up","down"]):
        def diffs(rows):return [r[k]-r[k-1] for r in rows if r[:3]==[u,j,d]]
        a,b=diffs(baseline),diffs(candidate)
        cvals=diffs(lift_only)
        ax.plot([np.median(a),np.median(b)],[i,i],color=".67")
        for data,c,m,label in [(a,"#195781","o","Canonical"),(b,"#b04920","s",f"+{offset} ms both"),(cvals,"#31865c","D",f"+{lift_offset} ms lift only")]:
            ax.scatter(data,[i]*len(data),marker="|",c=c,alpha=.55)
            ax.scatter(np.median(data),i,c=c,marker=m,label=label if i==0 else None)
    ax.axvline(0,color=".25",lw=1)
    ax.set_title(title);ax.set_xlabel("Simulated minus observed (ms)")
axes[0].set_yticks(range(8),[f"{u} · {j} {d}" for u in ["Unit 4","Unit 5"] for j in ["head","lift"] for d in ["up","down"]]);axes[0].invert_yaxis();axes[0].legend()
fig.suptitle("Held-out docked moves · symbols show medians, ticks show individual strokes")
fig.savefig(here/"canonical-transfer.png",dpi=165)
for u in ["unit4","unit5"]:
    def mae(rows,k):return np.mean([abs(r[k]-r[k-1]) for r in rows if r[0]==u])
    print(u,"onset MAE",mae(baseline,5),mae(candidate,5),"travel MAE",mae(baseline,7),mae(candidate,7))
    print(u,"lift-only candidate onset and travel MAE",mae(lift_only,5),mae(lift_only,7))
print("training offsets",offset,lift_offset)
