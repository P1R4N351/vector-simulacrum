from pathlib import Path
import csv
import matplotlib.pyplot as plt
import numpy as np

root=Path(__file__).parent
with (root/"summary.csv").open() as fd:
    rows=list(csv.DictReader(fd))
fig,axes=plt.subplots(1,2,figsize=(9,4),layout="constrained")
for k,title in (("first_flag_s","Time until in-position (s)"),("encoder_recovery_mm","Recovery from minimum (mm)")):
    ax=axes[0 if k=="first_flag_s" else 1]
    for j,(name,select) in enumerate([("Short",lambda x:x<.5),("Long",lambda x:x>1)]):
        group=[r for r in rows if select(float(r["observed_hold_s"]))]
        assert len(group)==8
        vals=[float(r[k]) for r in group]
        ax.scatter(j+np.linspace(-.10,.10,len(vals)),vals,color=["#005a78","#a04d19"][j])
        ax.plot([j-.15,j+.15],[np.median(vals)]*2,color="black")
        print(k,name,"median",np.median(vals),"range",min(vals),max(vals),"positive",sum(x>0 for x in vals))
    ax.set(xticks=[0,1],xticklabels=["0.1 s hold","1.5 s hold"],ylabel=title,xlim=(-.4,1.4))
fig.savefig(root/"hold.png",dpi=160)
