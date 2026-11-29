"""Score held-out physical recordings against paired common and per-axis replays."""
from pathlib import Path
import csv
import sys
import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
replays = Path(sys.argv[1])
trials = {"b": here/"physical-b.csv", "c": here.parent/"docked-idle-imu"/"unit-C.csv",
          "d": here/"physical-d.csv"}

def noise(path):
    data = np.genfromtxt(path, delimiter=",", names=True)
    values = np.column_stack([data[key] for key in ("ax", "ay", "az")])
    fresh = np.r_[True, np.any(np.diff(values, axis=0) != 0, axis=1)]
    return (values[fresh][12:] / 9.80665).std(axis=0, ddof=1)

fig, axes = plt.subplots(1, 3, figsize=(9, 3.4), sharey=True, layout="constrained")
with (here/"calm-replay-scores.csv").open("w") as stream:
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow("trial source x_mg y_mg z_mg mae_mg".split())
    for ax, (trial, physical) in zip(axes, trials.items(), strict=True):
        actual = noise(physical)
        for name, sd in [("Measured", actual)] + [
                (mode, noise(replays/f"calm-{trial}-{mode}.csv")) for mode in ("common", "axis")]:
            writer.writerow([trial, name, *sd, np.mean(abs(sd - actual))])
            ax.plot(range(3), sd, "o-", label=name)
        ax.set_xticks(range(3), ["X", "Y", "Z"])
        ax.set_title("Held-out "+trial.upper())
axes[0].legend()
axes[0].set_ylabel("Fresh-sample standard deviation (mg)")
fig.savefig(here/"calm-replay.png", dpi=150)
