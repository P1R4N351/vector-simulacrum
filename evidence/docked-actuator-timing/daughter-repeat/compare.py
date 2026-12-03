"""Compare docked captures to the original frozen actuator replay and its onset rules."""
import csv
import json
import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

here = Path(__file__).resolve().parent
archive = here.parent
frozen = Path(sys.argv[1]).resolve()
import subprocess
rev = subprocess.check_output(["git", "-C", str(frozen), "rev-parse", "HEAD"], text=True).strip()
if not rev.startswith("69260a7"):
    raise ValueError("Pass a checkout of the frozen 69260a7 replay")
sys.path.insert(0, str(frozen))
from diagnose_head_gyro import GyroReplay
from simulacrum import params, recording, replay
sys.path.insert(0, str(archive))
from analyze import measures

files = {"unit1": archive/"repeat/unit1.jsonl", "unit2": archive/"unit2.jsonl",
         "unit3": archive/"repeat/unit3.jsonl"}
files.update({p.stem:p for p in sorted(here.glob("unit*.jsonl"))})
scores, rejected = [], []
figures = {}
colors = ["#176087", "#926119", "#703d85", "#00866b", "#c64c31"]
for joint in ("head","lift"):
    fig, axes = plt.subplots(len(files), 2, figsize=(9,1.8*len(files)+1.2), sharex=True,sharey=True,layout="constrained",squeeze=False)
    figures[joint] = fig,axes
    axes[0,0].set_title("Raise"); axes[0,1].set_title("Lower")
    fig.suptitle(f"Docked {joint} strokes aligned at first motion\nSolid: measured repeats     Dashed: matched frozen replay")
    for ax in axes.flat:
        ax.axvline(0,color=".58",lw=.7);ax.grid(alpha=.18);ax.set_xlim(-.15,.95)
    for ax in axes[-1]:ax.set_xlabel("Seconds from first motion")
for unitidx,(bot,path) in enumerate(files.items()):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    states = [r for r in rows if r["k"]=="s"]
    prev = {}
    commands = [r for r in rows if r.get("name") in ("head","lift")]
    for c in commands:
        joint=c["name"];target=c["deg"] if joint=="head" else 32+60*c["norm"]
        old=prev.get(joint);prev[joint]=target
        if {old,target} != (set((-22,45)) if joint=="head" else set((32,92))):continue
        sign=np.sign(target-old); direction="up" if sign>0 else "down"
        samples=[r for r in states if -.30<=r["t"]-c["t"]<=1.53]
        t=np.array([r["t"]-c["t"] for r in samples])
        pos=np.array([r[joint] for r in samples]);gyro=-np.degrees([r["gyro"][1] for r in samples])
        if joint=="head":pos=np.degrees(pos)
        reason=None
        if sum(t<0)<2 or sum(t>1.25)<2:reason="missing baseline or endpoint"
        elif max(abs(np.median(pos[t<0])-old),abs(np.median(pos[t>1.25])-target))>5:reason="unmatched endpoint"
        if not reason:
            init=replay._state_at(samples,c["t"])
            v=params.values(params.load(model="vector_2" if bot=="unit3" else "vector_1"))
            sim=GyroReplay(values=dict(v,**replay.OPEN_TABLE),head_deg=np.degrees(init["head"]),lift_mm=init["lift"],noise_seed=0)
            series=replay._run(sim,recording.Segment(joint,joint,0,1.55,target=target),.32)
            matched=[series[round((x+.32)/sim.dt)-1] for x in t]
            signals=[(pos,gyro),(np.array([r["head_deg" if joint=="head" else "lift_mm"] for r in matched]),np.array([r["pitch_speed"] for r in matched]))]
            try:
                pair=[measures(t,x,y,joint,sign) for x,y in signals]
                if not np.isfinite(pair).all():reason="unresolved onset or crossing"
            except IndexError:reason="unresolved onset or crossing"
        if reason:
            rejected.append([bot,joint,direction,c["t"],reason]);continue
        ax=figures[joint][1][unitidx,int(sign<0)]
        for src,((p,_),(start,width,span,duration)) in enumerate(zip(signals,pair)):
            scores.append([bot,joint,direction,c["t"],["robot","frozen"][src],1000*start,1000*width,1000*duration,span])
            ax.plot(t-start,p,color="#262626" if src else colors[unitidx],ls="--" if src else "-",lw=1.15,alpha=.62)
    for joint,(_,axes) in figures.items():
        axes[unitidx,0].set_ylabel(bot+"\n"+("Angle (°)" if joint=="head" else "Height (mm)"))
for joint,(fig,_) in figures.items():fig.savefig(here/(joint+".png"),dpi=150);plt.close(fig)
for name,header,records in [("moves","unit joint direction command_s source onset_ms bracket_ms travel10_90_ms excursion",scores),("excluded","unit joint direction command_s reason",rejected)]:
    with (here/(name+".csv")).open("w") as f:
        w=csv.writer(f);w.writerow(header.split());w.writerows(records)
for bot in files:
    for joint in figures:
        for direction in ("up","down"):
            group=[r for r in scores if r[:3]==[bot,joint,direction]]
            if group:print(bot,joint,direction,len(group)//2,*[round(np.median([r[i] for r in group if r[4]==s])) for i in (5,7) for s in ("robot","frozen")])
