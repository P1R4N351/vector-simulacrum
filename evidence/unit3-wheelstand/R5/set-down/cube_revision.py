"""Paired shelf-contact times and loads for archived versus current cube geometry."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

here=Path(__file__).resolve().parent
def read(name):
    return np.genfromtxt(here/name,names=True,delimiter=",",dtype=None,encoding="utf-8",missing_values="",filling_values=np.nan)

def total(load):
    return sum(load[n] for n in ("shell_weight","rubber_weight","rail0_weight","rail1_weight"))

fig,axes=plt.subplots(1,2,figsize=(9,4),layout="constrained")
for j,step in enumerate(("1ms","0.5ms")):
    baseline=read(f"lateral-{step}.csv")
    original=read(f"seat-load-{step}.csv")
    keep=(baseline["first_contact_body"]=="fork")&(baseline["release_gravity_error_deg"]<=5)
    for mode in (("shape","current") if j==0 else ("current",)):
        new=read(f"lateral-{mode}-{step}.csv")
        load=read(f"seat-load-{mode}-{step}.csv")
        for col in ("side","yaw_deg","forward_mm","vertical_mm"):
            for table in (new,load,original):
                np.testing.assert_array_equal(table[col],baseline[col])
        new_hold=new["first_floor_s"]>=.35
        new_match=(new["release_gravity_error_deg"]<=5)&(new["first_contact_body"]=="fork")
        assert np.isfinite(new["first_floor_s"]).all()
        assert np.max(np.abs(total(load)-load["momentum_weight"]))<1e-9
        print(step,mode,"held",new_hold.sum(),"max ms",1000*new["first_floor_s"].max(),
              "fixed cohort medians",np.median(total(original)[keep]),np.median(total(load)[keep]),
              "new pose cohort",new_match.sum(),np.median(total(load)[new_match]),
              "max paired delta ms",1000*np.max(abs(new["first_floor_s"]-baseline["first_floor_s"])))
        if mode=="current":
            axes[0].scatter(1000*baseline["first_floor_s"],1000*new["first_floor_s"],s=10,alpha=.55,label=step)
            axes[1].scatter(total(original)[keep],total(load)[keep],s=18,alpha=.65,label=step)
for ax,label in zip(axes,("Time to shelf (ms)","Mean support / cube weight")):
    limits=(min(ax.get_xlim()[0],ax.get_ylim()[0]),max(ax.get_xlim()[1],ax.get_ylim()[1]))
    ax.plot(limits,limits,":",color="gray")
    ax.set(xlabel="Archived cube · "+label,ylabel="Current cube · "+label,aspect="equal",xlim=limits,ylim=limits)
    ax.legend(fontsize=8)
fig.savefig(here/"cube-revision.png",dpi=160)

# Frontmost occupied x at the horizontal midplane, across the +Y half face.
import sys
from xml.etree import ElementTree as ET
if len(sys.argv)>1:
    fig,ax=plt.subplots(figsize=(7,4),layout="constrained")
    for label,path in (("Archived cube",sys.argv[1]),("Current cube",here.parents[3]/"web/public/robot/vector2/vector-free.xml")):
        geoms=ET.parse(path).findall(".//body[@name='cube']/geom")
        centers=np.array([np.fromstring(g.get("pos"),sep=" ") for g in geoms])*1000
        half=np.array([np.fromstring(g.get("size"),sep=" ") for g in geoms])*1000
        ys=np.arange(0,22.61,.01)
        front=[]
        for y in ys:
            inside=(abs(centers[:,1]-y)<=half[:,1])&(abs(centers[:,2])<=half[:,2])
            front.append(np.max((centers+half)[inside,0]) if inside.any() else np.nan)
        ax.plot(ys,front,label=label)
    ax.set(xlabel="Lateral coordinate (mm)",ylabel="Frontmost shell x at mid-height (mm)")
    ax.legend()
    fig.savefig(here/"cube-recess.png",dpi=160)
