"""Threshold sensitivity, transfer and first-second error on endpoint-qualified lift strokes."""
import csv
import json
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
thresholds = (.15,.5,1,2,5,10,30)

def crossing(t, displacement, threshold):
    hit = displacement > threshold
    i, = np.where((t[:-1]>=0) & hit[:-1] & hit[1:])
    if not len(i): raise ValueError("no sustained crossing")
    k = i[0]
    return 500*(max(0,t[k-1])+t[k])

scores=[]
for folder in (ROOT,ROOT/"holdout1"):
    first = folder==ROOT
    with (folder/("moves.csv" if first else "scores.csv")).open() as f:
        strokes=[r for r in csv.DictReader(f) if r["joint"]=="lift" and r["source"]==("robot" if first else "physical")]
    for unit in sorted({r["unit"] for r in strokes}):
        path={"unit1":ROOT.parent/"repeat/unit1.jsonl","unit2":ROOT.parent/"unit2.jsonl","unit3":ROOT.parent/"repeat/unit3.jsonl"}.get(unit,folder/(unit+".jsonl"))
        states=[r for r in map(json.loads,path.read_text().splitlines()) if r["k"]=="s"]
        t=np.array([r["t"] for r in states])
        curves={"physical":np.array([r["lift"] for r in states])}
        for model in ("canonical","reset"):
            m=np.genfromtxt(folder/f"{model}-{unit}.csv",delimiter=",",names=True)
            assert np.allclose(t,m["t"]) and np.all(m["on_dock"])
            curves[model]=m["lift"]
        for r in (r for r in strokes if r["unit"]==unit):
            dt=t-float(r["command_s"]); take=(dt>=-.3)&(dt<1.53);x=dt[take]; pos=curves["physical"][take]
            for label,curve in curves.items():
                y=curve[take];baseline=np.median(y[x<0]);sign=1 if r["direction"]=="up" else -1
                progress=(y-baseline)*sign
                errors=(y-pos)[(x>=0)&(x<=1)]
                scores.append([folder.name,unit,r["direction"],r["command_s"],label,baseline,np.ptp(y[x<0]),np.sqrt(np.mean(errors**2)),*[crossing(x,progress,h) for h in thresholds]])
with (HERE/"thresholds.csv").open("w") as f:
    w=csv.writer(f);w.writerow(["session","unit","direction","command_s","source","baseline_mm","rest_range_mm","rmse_mm",*[f"ms_to_{h:g}mm" for h in thresholds]]);w.writerows(scores)
fig,axes=plt.subplots(2,2,figsize=(9,6),sharex=True,sharey=True,layout="constrained")
for session in (ROOT.name,"holdout1"):
    for unit in sorted({r[1] for r in scores if r[0]==session}):
        for direction in ("up","down"):
            group=[r for r in scores if r[:3]==[session,unit,direction]]
            physical=np.array([r[8:] for r in group if r[4]=="physical"])
            for label,color,ls in [("canonical","#186186","-"),("reset","#b45022","--")]:
                rows=[r for r in group if r[4]==label]
                error=np.array([r[8:] for r in rows])-physical
                print(session,unit,direction,label,"MAE at .15/2/30 mm:",np.round(np.abs(error).mean(axis=0)[[0,3,6]],1),"height RMSE:",round(np.mean([r[7] for r in rows]),2))
                if session=="holdout1":
                    ax=axes[int(unit=="unit5"),int(direction=="down")]
                    ax.plot(thresholds,np.median(error,axis=0),ls,marker="o",ms=3,color=color,label=label)
                    ax.set_title(unit+" · "+direction)
for ax in axes.flat:ax.axhline(0,color=".45",lw=.8);ax.set_xscale("log");ax.grid(alpha=.2)
axes[0,0].legend();fig.supxlabel("Sustained displacement threshold (mm)");fig.supylabel("Median simulated minus physical crossing time (ms)");fig.savefig(HERE/"transfer.png",dpi=165)
