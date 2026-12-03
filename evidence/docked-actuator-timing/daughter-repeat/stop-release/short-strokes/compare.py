"""Compare frozen replays on the recorded workshop short lowers."""
import csv
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

out = Path(__file__).resolve().parent
def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))

source = out.parents[3] / "workshop-joints-20261127/lift-duration/short-repeat/recording.csv"
rows = read(source)
states = [r for r in rows if r["event"] == "state"]
commands = [r for r in rows if r["event"] == "command"][1::2]
assert len(commands) == 12 and all(float(r["target_mm"]) == 32 for r in commands)
times = np.array([float(r["s"]) for r in states])
sources = [states] + [read(Path(arg) / "replay.csv") for arg in sys.argv[1:]]
assert len(sources) == 3
for s in sources:
    assert np.array_equal(times, [float(r["s"]) for r in s]) and all(int(r["on_dock"]) for r in s)
fig, axes = plt.subplots(2, 2, figsize=(10, 6), layout="constrained")
results = []
for i, cmd in enumerate(commands):
    t = times - float(cmd["s"])
    use = (t > -.2) & (t < 1.05)
    x = t[use]
    col = int(float(cmd["duration_s"]) > .2)
    curves = []
    for data, label, color in zip(sources, ["Robot","Frozen","Delayed reset"], ["#333333","#0072b2","#d55e00"]):
        y = np.array([float(r["lift_mm"]) for r in data])[use]
        curves.append(y)
        axes[0,col].plot(x, y, color=color, alpha=.55, lw=1, label=label if i < 2 else None)
    axes[1,col].plot(x, curves[2]-curves[1], color="#8255a3", lw=1)
    for label, y in zip(["frozen","delayed"], curves[1:]):
        after = x >= 0
        result = [i+1,cmd["duration_s"],label,np.sqrt(np.mean((y[after]-curves[0][after])**2))]
        for threshold in (.15,2,6):
            def onset(curve):
                crossed = np.median(curve[x<0])-curve >= threshold
                k = np.flatnonzero(after[:-1] & crossed[:-1] & crossed[1:])
                return x[k[0]] if len(k) else np.nan
            result.append(1000*(onset(y)-onset(curves[0])))
        results.append(result)
for j, title in enumerate(["132 ms request","600 ms request"]):
    axes[0,j].set_title(title)
    axes[0,j].legend()
    axes[1,j].set_xlabel("Seconds from command")
axes[0,0].set_ylabel("Lift height (mm)")
axes[1,0].set_ylabel("Delayed minus frozen (mm)")
fig.savefig(out/"overlay.png",dpi=150)
with (out/"scores.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["trial","duration_s","model","height_rmse_mm","onset_error_ms_0.15mm","onset_error_ms_2mm","onset_error_ms_6mm"])
    w.writerows(results)
for duration in sorted({r[1] for r in results}):
    for model in ("frozen","delayed"):
        scores=np.array([r[3:] for r in results if r[1:3]==[duration,model]])
        print(duration,model,np.mean(abs(scores),axis=0))
