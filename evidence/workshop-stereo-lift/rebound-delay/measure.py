"""Estimate time remaining when a lowering fork first gains one encoder increment."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

here = Path(__file__).resolve().parent
sessions = ["recovery", "recovery-repeat", "speed-crossover", "height-crossover", "target-crossover"]

def moves(name):
    with (here.parent / name / "sdk.csv").open() as src:
        rows = list(csv.DictReader(src))
    starts = [i for i, r in enumerate(rows) if r["event"] == "command"]
    result = []
    for n, i in enumerate(starts[1:], 1):
        target = float(rows[i]["target"])
        if target >= float(rows[starts[n-1]]["target"]):
            continue
        stop = starts[n+1] if n+1 < len(starts) else len(rows)
        states = [r for r in rows[i+1:stop] if r["event"] == "state"]
        t = np.array([float(r["relative_s"]) - float(rows[i]["relative_s"]) for r in states])
        height = np.array([float(r["lift_mm"]) for r in states])
        flag = np.array([int(r["in_position"]) for r in states])
        off = np.flatnonzero(flag == 0)[0]
        ready = off + np.flatnonzero(flag[off:] == 1)[0]
        h = height[off:ready+1]
        low = np.minimum.accumulate(h)
        events = np.flatnonzero((low < target) & (h-low >= .30))
        detect = t[off+events[0]] if len(events) else np.nan
        # Retrospective diagnostic only. Identifying the final step requires future samples.
        changes = np.flatnonzero(abs(np.diff(h)) >= .30) + 1
        last = t[off+changes[-1]] if len(changes) else np.nan
        result.append((name, len(result)+1, target, t[ready], detect, last))
    return result

runs = [move for session in sessions for move in moves(session)]
training = [r for r in runs if r[0] == sessions[0] and r[3] > r[4]]
delay = np.median([ready-detect for _,_,_,ready,detect,_ in training])
baseline = np.median([r[3] for r in training])
fig, ax = plt.subplots(figsize=(9,4.5), layout="constrained")
with (here / "trials.csv").open("w") as out:
    w = csv.writer(out, lineterminator="\n")
    w.writerow(["session","lower","target_mm","ready_s","detected_s","remaining_s","forecast_ready_s","matched_baseline_s","last_encoder_step_s","final_dwell_s"])
    for name,i,target,ready,det,last in runs:
        usable = det < ready
        w.writerow([name,i,target,ready,det,ready-det,det+delay if usable else "",baseline if usable else "",last,ready-last])
for j, name in enumerate(sessions):
    group = [r for r in runs if r[0]==name]
    lead = np.array([r[3]-r[4] for r in group if r[3]>r[4]])
    same = sum(r[3]==r[4] for r in group)
    print(name,len(group),len(lead),same,np.round(lead,3), "mae", np.mean(abs(lead-delay)) if len(lead) else None,
          "baseline",np.mean([abs(r[3]-baseline) for r in group if r[3]>r[4]]) if len(lead) else None)
    ax.scatter(j+np.linspace(-.1,.1,len(lead)),1000*lead)
ax.axhline(delay*1000, color="black", ls="--", label="Median from first session")
ax.set_xticks(range(len(sessions)),sessions,rotation=12)
ax.set_ylabel("Time from first detected rise to in-position (ms)")
ax.legend()
fig.savefig(here / "delay.png",dpi=160)
print("calibration",delay,baseline)
