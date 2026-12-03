"""Score the preselected 120 ms lift offset on a second physical session per robot."""
import csv
import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from analyze import crossing, measures

rows = []
excluded = []
fig, axes = plt.subplots(2, 2, figsize=(10, 6), sharex=True, sharey=True, layout="constrained")
for i, unit in enumerate(("unit4", "unit5")):
    log = [json.loads(l) for l in (HERE / f"{unit}.jsonl").read_text().splitlines()]
    states = [r for r in log if r["k"] == "s"]
    assert log[0]["dock"] and log[-1]["dock"] and all(r["code"] == 0 for r in log if "code" in r)
    t = np.array([r["t"] for r in states])
    sim = [np.genfromtxt(HERE / f"{s}-{unit}.csv", names=True, delimiter=",") for s in ("canonical", "liftOnly")]
    assert all(np.allclose(s["t"], t) and np.all(s["on_dock"]) for s in sim)
    prev = {}
    for cmd in log:
        joint = cmd.get("name")
        if joint not in ("head", "lift"):
            continue
        target = cmd["deg"] if joint == "head" else 32 + 60 * cmd["norm"]
        old = prev.get(joint)
        prev[joint] = target
        if {target, old} != ({-22, 45} if joint == "head" else {32, 92}):
            continue
        sign = np.sign(target-old)
        dt = t-cmd["t"]
        mask = (dt >= -.30) & (dt <= 1.53)
        x = dt[mask]
        pos = np.array([r[joint] for r in states])[mask]
        if joint == "head":
            pos = np.degrees(pos)
        if sum(x<0)<2 or sum(x>1.25)<2 or max(abs(np.median(pos[x<0])-old), abs(np.median(pos[x>1.25])-target))>5:
            excluded.append([unit, joint, cmd["t"], "baseline/endpoint"]); continue
        signals = [(pos, -np.degrees([r["gyro"][1] for r in states])[mask])] + [(s[joint][mask],s["pitch_speed"][mask]) for s in sim]
        m = [measures(x,p,g,joint,sign) for p,g in signals]
        if not np.isfinite(m).all(): raise ValueError("Unresolved crossing")
        for label,stats,(curve,_) in zip(("physical","canonical","liftOnly"),m,signals):
            progress = sign*(curve-np.median(curve[x<0]))
            mid_ms = 1000*crossing(x,progress,np.median(progress[x>1.25])/2)
            rows.append([unit,joint,"up" if sign>0 else "down",cmd["t"],label,stats[0]*1000,stats[3]*1000, np.sqrt(np.mean((curve[(x>=0)&(x<=1)]-pos[(x>=0)&(x<=1)])**2)),mid_ms])
        if joint=="lift":
            ax=axes[i,int(sign<0)]
            for (p,_),color,ls,label in zip(signals,["#166799","#373737","#ca5b21"],["-","--",":"],["Physical","Canonical","+120 ms lift"]):
                ax.plot(x,p,color=color,ls=ls,alpha=.7,lw=1.6,label=label)
    print(unit,"SDK states",len(states),"final dock",log[-1]["dock"])
for i in range(2):
    axes[i,0].set_ylabel(f"Unit {i+4} height (mm)")
    axes[1,i].set_xlabel("Seconds after command")
    axes[0,i].set_title(["Lift raise","Lift lower"][i])
for ax in axes.flat:
    ax.set_xlim(-.1,1);ax.grid(alpha=.18)
h,l=axes[0,0].get_legend_handles_labels()
fig.legend(h[:3],l[:3],loc="outside lower center",ncol=3)
fig.suptitle("Independent docked repeats · fixed 120 ms lift dispatch offset")
fig.savefig(HERE/"lift-repeat.png",dpi=160)
for fname,header,data in [("scores","unit joint direction command_s source onset_ms travel_ms position_rmse_0_1s command_to_midpoint_ms",rows),("excluded","unit joint command_s reason",excluded)]:
    with (HERE/(fname+".csv")).open("w") as f:
        w=csv.writer(f);w.writerow(header.split());w.writerows(data)
for unit in ("unit4","unit5"):
    for joint in ("head","lift"):
        group=[r for r in rows if r[:2]==[unit,joint]]
        vals=[np.array([r[5:7] for r in group if r[4]==s]) for s in ("physical","canonical","liftOnly")]
        print(unit,joint,len(vals[0]),"onset/travel MAE",*[np.round(np.abs(v-vals[0]).mean(axis=0),1) for v in vals[1:]])
        if joint=="lift": print("Mean per-stroke lift RMSE (mm)", *[round(np.mean([r[7] for r in group if r[4]==s]),2) for s in ("canonical","liftOnly")])
        if joint=="lift":
            mid=[np.array([r[8] for r in group if r[4]==s]) for s in ("physical","canonical","liftOnly")]
            print("Mean signed midpoint error (ms)", *[round(np.mean(v-mid[0]),1) for v in mid[1:]])
print("Excluded",excluded)
