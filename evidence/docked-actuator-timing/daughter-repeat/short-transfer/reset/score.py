"""Score the frozen reset change on new short strokes at paired receipt times."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

out = Path(__file__).resolve().parent
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def crossing(t, y, height):
    idx = np.flatnonzero((t[1:] >= 0) & (y[:-1] > height) & (y[1:] <= height))
    if not len(idx):
        raise ValueError(f"Missing {height} mm crossing")
    i = idx[0]
    return t[i] + (t[i+1]-t[i])*(height-y[i])/(y[i+1]-y[i])

metrics = ["onset_015_ms","onset_070_ms","travel_2mm_ms","travel_6mm_ms","band_41_38_ms","endpoint_mm","height_rmse_mm"]
scores = []
fig, axes = plt.subplots(2, 2, figsize=(10, 6), layout="constrained", sharex=True, sharey=True)
for a, unit in zip(axes, ["unit4","unit5"]):
    raw = read(out.parent/unit/"recording.csv")
    states = [r for r in raw if r["event"] == "state"]
    sources = [states, read(out.parent/unit/"replay.csv"), read(out/unit/"replay.csv")]
    t = np.array([float(r["s"]) for r in states])
    for src in sources:
        assert np.array_equal(t,[float(r["s"]) for r in src])
        assert all(int(r["on_dock"]) for r in src)
    commands = [r for r in raw if r["event"] == "command" and r["target_mm"] == "32"]
    assert len(commands) == 6
    for i,c in enumerate(commands):
        x = t-float(c["s"])
        mask = (x>=-.2)&(x<1.05)
        x=x[mask]
        after = x>=0
        dur=float(c["duration_s"])
        ax=a[int(dur>.2)]
        for src, model, color in zip(sources,["Physical","Frozen","Delayed reset"],["#222222","#0072b2","#d55e00"]):
            y=np.array([float(r["lift_mm"]) for r in src])[mask]
            start=np.median(y[x<0])
            cross=[1000*crossing(x,y,start-h) for h in (.15,.7,2,6)]
            band=1000*(crossing(x,y,38)-crossing(x,y,41))
            measures=np.array(cross+[band,np.median(y[x>=.85])])
            if model=="Physical":
                observed=measures
                physical_height=y
            else:
                rmse=np.sqrt(np.mean((y[after]-physical_height[after])**2))
                scores.append([unit,i+1,dur,model,*(measures-observed),rmse])
            ax.plot(x,y,color=color,alpha=.65,lw=1,ls="--" if model=="Delayed reset" else "-",label=model if i in (0,1) else None)
        ax.set_title(f"{unit} · {1000*dur:.0f} ms request")
    for ax in a:
        ax.legend()
        ax.set_ylabel("Lift height (mm)")
for ax in axes[-1]: ax.set_xlabel("Seconds from command")
fig.savefig(out/"overlay.png",dpi=160)
with (out/"scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["unit","trial","duration_s","model",*metrics])
    w.writerows(scores)
for unit in ("unit4","unit5"):
    for duration in (.132,.6):
        for model in ("Frozen","Delayed reset"):
            vals=[r[4:] for r in scores if r[0]==unit and r[2]==duration and r[3]==model]
            print(unit,duration,model,np.round(np.mean(np.abs(vals),axis=0),2))
