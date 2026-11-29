"""Compare accumulated cube-frame specific force from the end of the low pair."""
from pathlib import Path
import csv
import gzip
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
unit=here.parents[2]
shelf=unit/"shelf-roll-stop"
fig,axs=plt.subplots(2,2,figsize=(10,6),layout="constrained")
windows=(3,6,9,12)
rates=((0,0),(-4,0),(0,2),(0,4))
def record(w,event,source,rate,phase,samples):
    for n in windows:
        x=samples[:n]
        w.writerow([event,source,*rate,phase,n,*x.sum(axis=0),x[:,0].min(),np.maximum(-1-x[:,0],0).sum()])
def plot(axes,xyz,label,color):
    idx=np.arange(1,len(xyz)+1)
    axes[0].plot(idx,xyz[:,0],'.-',label=label,color=color)
    axes[1].plot(idx,np.cumsum(xyz[:,0]),'.-',label=label,color=color)
with (here/"pulse.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["event","source","wx","wy","phase_ms","slots","sum_x_g_slots","sum_y_g_slots","sum_z_g_slots","min_x_g","excess_below_minus_1g_g_slots"])
    for axes,(event,path,sec,slot,fixed) in zip(axs,[
        ("pickup",unit/"R5/cube.csv.gz",39.980848,0,5),
        ("shelf",shelf/"S22B/cube.csv.gz",37.020336,1,15)]):
        with gzip.open(path,"rt") as src:
            rows=list(csv.DictReader(src))
        start=next(i for i,r in enumerate(rows) if float(r["sec"])==sec and int(r["slot"])==slot)
        subset=rows[start:start+14]
        assert [int(r["slot"]) for r in subset]==[(slot+j)%3 for j in range(14)]
        xyz=np.array([[int(r[c])/8192 for c in "xyz"] for r in subset[2:]])
        record(w,event,"physical",("",""),"",xyz)
        plot(axes,xyz,"Recorded","black")
        a=np.loadtxt(shelf/"release-pitch"/(event+".csv.gz"),delimiter=",",skiprows=1)
        for color,rate in enumerate(rates):
            for phase in range(0,30,5):
                b=a[(a[:,10]==rate[0])&(a[:,11]==rate[1])&(a[:,2]==phase)]
                assert np.all(b[:,6]==np.arange(len(b))%3)
                samples=b[:,7:10]/8192
                pairs=[j for j in range(slot,len(samples)-4,3) if np.max(np.linalg.norm(samples[j:j+2],axis=1))<.05]
                assert len(pairs)<=1
                if not pairs: continue
                pulse=samples[pairs[0]+2:pairs[0]+14]
                assert pulse.shape==(12,3)
                record(w,event,"sim",rate,phase,pulse)
                if phase==fixed: plot(axes,pulse,str(rate),"C"+str(color))
        axes[0].set(title=f"{event.capitalize()} · fixed {fixed} ms phase",ylabel="Cube X specific force (g)")
        axes[1].set(title=f"{event.capitalize()} · cumulative X",ylabel="Sum (g·slots)")
        for ax in axes:
            ax.axhline(0,color="grey",lw=.7)
            ax.set_xlabel("Slot after low pair")
axs[0,0].legend(fontsize=7,ncol=2)
fig.savefig(here/"pulse.png",dpi=150)
