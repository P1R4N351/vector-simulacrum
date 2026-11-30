"""Summarize lateral trials that touched the fork and retained the recorded attitude."""
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

here=Path(__file__).resolve().parent
fig,panels=plt.subplots(1,2,figsize=(9,4),layout="constrained",sharey=True)
for ax,step in zip(panels,("1","0.5")):
    load=np.genfromtxt(here/f"seat-load-{step}ms.csv",delimiter=",",names=True)
    seats=np.genfromtxt(here/f"lateral-{step}ms.csv",delimiter=",",names=True,dtype=None,encoding="utf-8")
    for k in ["side","yaw_deg","forward_mm","vertical_mm"]:
        np.testing.assert_array_equal(load[k],seats[k])
    selected=load[(seats["first_contact_body"]=="fork")&(load["gravity_error_deg"]<=5)]
    parts=[selected[n] for n in ("shell_weight","rubber_weight","rail0_weight","rail1_weight")]
    net=sum(parts)
    print(step,len(net),"net min median max",np.percentile(net,[0,50,100]),"half weight ms",
          np.percentile(1000*selected["half_weight_s"],[0,50,100]),"bilateral cases",sum(selected["bilateral_fork_s"]>0),
          "balance error",max(abs(net-selected["momentum_weight"])),"mean parts",np.mean(parts,axis=1))
    order=np.argsort(net)
    for label,a in zip(("Fork on shell","Fork on rubber","Upper link","Lower link"),parts):
        ax.plot(np.arange(len(net)),a[order],".",label=label)
    ax.plot(net[order],"k-",label="Total")
    ax.axhline(1,color=".6",ls=":")
    ax.set(xlabel="Trials ordered by total support",title=f"{step} ms solver step")
panels[0].set_ylabel("Mean upward contact force / cube weight")
panels[0].legend(fontsize=8)
fig.savefig(here/"seat-load.png",dpi=160)
