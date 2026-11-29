"""Predict repeat trial outcomes from encoder samples available by 600 ms."""
import csv
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

def read(path):
    with path.open() as src:
        return list(csv.DictReader(src))

def trials(folder):
    rows = read(folder / "sdk.csv")
    outcomes = read(folder / "summary.csv")
    starts = [i for i, row in enumerate(rows) if row["event"] == "command"]
    result = []
    for i, j in zip(starts, starts[1:] + [len(rows)]):
        if rows[i]["target"] != "52":
            continue
        states = [r for r in rows[i+1:j] if r["event"] == "state"]
        t = np.array([float(r["relative_s"]) - float(rows[i]["relative_s"]) for r in states])
        h = np.array([float(r["lift_mm"]) for r in states])
        idx = np.searchsorted(t, np.arange(.2, .601, .05), side="right") - 1
        assert min(idx) >= 0 and max(t[idx]) <= .6
        outcome = outcomes[len(result)]
        ready, rise = (float(outcome[k]) for k in ("first_flag_s", "encoder_recovery_mm"))
        assert ready > .6
        start = float(rows[i]["relative_s"])
        pre = [float(r["lift_mm"]) for r in rows[:i] if r["event"] == "state"
               and start - .2 <= float(r["relative_s"]) < start]
        assert len(pre) >= 2
        result.append((t, h, h[idx], ready, rise, np.median(pre)))
    assert len(result) == len(outcomes) == 6
    return result

base = Path(__file__).resolve().parent
training = trials(base.parent / "recovery")
repeat = trials(base)
median = np.median([r[3] for r in training])
fig, axes = plt.subplots(2, 3, figsize=(12, 6), sharex=True, sharey=True, layout="constrained")
with (base / "forecast.csv").open("w") as dest:
    w = csv.writer(dest, lineterminator="\n")
    w.writerow(["trial", "training_neighbor", "distance_mm", "flag_s", "predicted_s", "baseline_s", "rise_mm", "predicted_rise_mm", "start_mm", "posture_ready_s", "posture_rise_mm"])
    for i, ((t, h, feature, ready, rise, posture), ax) in enumerate(zip(repeat, axes.flat), 1):
        distance = [np.mean(abs(row[2] - feature)) for row in training]
        j = int(np.argmin(distance))
        tt, hh, _, predicted, expected, _ = training[j]
        distances = [abs(round(r[5]*100)-round(posture*100)) for r in training]
        closest = [r for r,d in zip(training, distances) if d == min(distances)]
        w.writerow([i, j+1, distance[j], ready, predicted, median, rise, expected, posture, np.mean([r[3] for r in closest]), np.mean([r[4] for r in closest])])
        for x, y, end, label, color in [(tt, hh, predicted, "Earlier match", "#b66c12"), (t, h, ready, "Held-out lower", "#145b8a")]:
            ax.step(x[x<=end], y[x<=end], where="post", color=color, label=label)
            ax.scatter(end, y[np.argmin(abs(x-end))], color=color, s=18)
        ax.axvspan(0, .6, color="gray", alpha=.1)
        ax.set(title=f"Trial {i}  ·  earlier match {j+1}", xlim=(0,1.55))
        ax.label_outer()
axes.flat[0].legend(fontsize=8)
fig.supxlabel("Time from lower command (s)")
fig.supylabel("Lift encoder height (mm)")
fig.savefig(base / "forecast.png", dpi=150)
