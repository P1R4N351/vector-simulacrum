"""Summarize errors for the inertia selected using the two calibration sessions."""
from pathlib import Path
import csv
from statistics import mean
import matplotlib.pyplot as plt

base=Path(__file__).resolve().parent
with (base/"scores.csv").open() as f:
    rows=list(csv.DictReader(f))
train=[r for r in rows if r["session"]!="hold-crossover"]
test=[r for r in rows if r["session"]=="hold-crossover"]
factors=sorted({int(r["inertia_factor"]) for r in train})
fig,(ax,b)=plt.subplots(1,2,figsize=(10,4.5),layout="constrained")
for target in ("64","52"):
    prefix="Raise" if target=="64" else "Lower"
    ax.plot(range(len(factors)),[mean(float(r["trajectory_rmse_mm"]) for r in train if int(r["inertia_factor"])==m and r["target_mm"]==target) for m in factors],".-",label=prefix)
for factor in sorted({int(r["inertia_factor"]) for r in test}):
    sel=[r for r in test if int(r["inertia_factor"])==factor and r["target_mm"]=="52"]
    b.plot(range(1,17),[float(r["sim_recovery_mm"]) if r["sim_recovery_mm"] else float("nan") for r in sel],".-",label=f"Sim ×{factor}")
    for target in ("64","52"):
        g=[r for r in test if int(r["inertia_factor"])==factor and r["target_mm"]==target]
        print(factor,target,"height RMSE",mean(float(r["trajectory_rmse_mm"]) for r in g),"ready MAE",mean(abs(float(r["sim_ready_s"])-float(r["physical_ready_s"])) for r in g if r["sim_ready_s"]),"reported",sum(bool(r["sim_ready_s"]) for r in g))
b.plot(range(1,17),[float(r["physical_recovery_mm"]) for r in sel],"kx",label="Measured")
ax.set(xticks=range(len(factors)),xticklabels=factors,xlabel="Multiplier of canonical joint armature",ylabel="Mean trajectory RMSE (mm)",title="Earlier recordings")
b.set(xlabel="Lower number",ylabel="Recovery from minimum (mm)",title="Held-out hold-duration session")
for panel in (ax,b):panel.legend()
fig.savefig(base/"inertia.png",dpi=150)
