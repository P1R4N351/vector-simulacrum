"""Cross-check optically compatible R5 releases against the independent cube packet channels."""
import csv
import gzip
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
unit = here.parents[2]
refdir = unit / "shelf-roll-stop"
with (here / "two-face-matches.csv").open() as src:
    fits = [r for r in csv.DictReader(src) if r["fit"]=="both" and float(r["depth_adjust_px"])==0]
starts = {(int(float(r["wx"])),int(float(r["wy"]))): int(r["offset_ms"]) for r in fits}
with (here.parent / "rock.csv").open() as src:
    first = float(next(r["registered_s"] for r in csv.DictReader(src) if int(r["frame"])==352))
conditions = [("pickup", unit/"R5/cube.csv.gz",39.980848,0), ("shelf",refdir/"S22B/cube.csv.gz",37.020336,1)]
fig,axes=plt.subplots(2,3,figsize=(11,6),layout="constrained",sharex=True,sharey=True)
with (here/"force.csv").open("w") as out:
    w=csv.writer(out,lineterminator="\n")
    w.writerow(["event","wx","wy","phase_ms","low_pair","xyz_rmse_g","sim_x_at_real_peak_g","sim_y_at_real_peak_g","sim_z_at_real_peak_g","low_packet_offset_ms","peak_packet_offset_ms"])
    for row_axes,(event,path,receipt,slot) in zip(axes,conditions):
        with gzip.open(path,"rt") as f:
            r=list(csv.DictReader(f))
        i=next(i for i,v in enumerate(r) if float(v["sec"])==receipt and int(v["slot"])==slot)
        recorded=np.array([[int(v[c]) for c in "xyz"] for v in r[i:i+5]])/8192
        peak=int(np.argmax(np.linalg.norm(recorded[2:],axis=1)))+2
        a=np.loadtxt(refdir/"release-pitch"/(event+".csv.gz"),delimiter=",",skiprows=1)
        waves={}
        for rate in [(0,0),*starts]:
            for phase in range(0,30,5):
                block=a[(a[:,10]==rate[0])&(a[:,11]==rate[1])&(a[:,2]==phase)]
                assert len(block)>0 and np.all(block[:,6]==np.arange(len(block))%3)
                xyz=block[:,7:10]/8192
                matches=[j for j in range(slot,len(block)-4,3) if np.max(np.linalg.norm(xyz[j:j+2],axis=1))<.05]
                assert len(matches)<=1
                if not matches:
                    w.writerow([event,*rate,phase,0]+[""]*6)
                    continue
                j=matches[0]
                wave=xyz[j:j+5]
                err=np.sqrt(np.mean((wave[2:]-recorded[2:])**2))
                waves[rate,phase]=(err,wave)
                offsets=["",""]
                if event=="pickup" and rate in starts:
                    # Receipt minus simulated packet production, assuming both release events correspond.
                    offsets=[(float(r[i+k]["sec"])-first)*1000+starts[rate]-5*block[j+k,3] for k in (0,peak)]
                w.writerow([event,*rate,phase,1,err,*wave[peak],*offsets])
        baseline_phase=min((p for rate,p in waves if rate==(0,0)),key=lambda p:waves[(0,0),p][0])
        for k,ax in enumerate(row_axes):
            ax.plot(range(5),recorded[:,k],"ko-",label="Recorded")
            for rate in [(0,0),*starts]:
                if (rate,baseline_phase) in waves:
                    ax.plot(range(5),waves[rate,baseline_phase][1][:,k],".--",label=str(rate))
            ax.set(title=f"{event.capitalize()} · {'XYZ'[k]} · {baseline_phase} ms",xticks=range(5))
        row_axes[0].set_ylabel("Acceleration (g)")
axes[0,0].legend(fontsize=7)
fig.supxlabel("Consecutive sample slots from first low-force slot")
fig.savefig(here/"force.png",dpi=150)
