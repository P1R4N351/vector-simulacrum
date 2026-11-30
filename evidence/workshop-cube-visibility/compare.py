from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharey=True)
for ax, name in zip(axes, ["initial", "repeat"]):
    def read(file):
        return np.genfromtxt(root / name / file, names=True, delimiter=",")
    windows, observations, head = (read(f) for f in ["windows.csv","observations.csv","encoder.csv"])
    start = windows["start_s"][0]
    ax.plot(head["sec"]-start, head["head_deg"], color="#237488", label="Measured head angle")
    for w in windows:
        ax.axvspan(w["start_s"]-start,w["end_s"]-start,color="#527795",alpha=.1)
    ax.scatter(observations["time_s"]-start,np.full(len(observations),-18),marker="|",s=95,color="#B44723",label="Cube observation")
    ax.set(xlim=(-1,windows["end_s"][-1]-start+.5),ylim=(-22,22),ylabel="Head angle (°)",title=name.capitalize()+" sweep")
axes[0].legend(loc="upper right",fontsize=8,ncol=2)
axes[-1].set_xlabel("Seconds from first observation window")
fig.tight_layout()
fig.savefig(root/"head-and-cube.png",dpi=160)
