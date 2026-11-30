"""Regenerate the transition brackets and optical overlay from the two traces."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
def read(name):
    return np.genfromtxt(root / name, names=True, delimiter=",")
cmd = read("commands.csv")
cam = read("optical.csv")
t = cam["sec"]
signal = cam["cube_green_p95"]
# Midpoint between the median settled green and dark samples.
settled = [[], []]
for a, b in zip(cmd, cmd[1:]):
    mask = (t > a["issue"] + .35) & (t < b["issue"])
    settled[int(a["lit"])].extend(signal[mask])
threshold = np.mean([np.median(v) for v in settled])
fig, ax = plt.subplots(figsize=(10, 4))
ax.plot(t, signal, label="Cube green excess (95th percentile)")
ax.plot(t, cam["reference_green_p95"], color="gray", label="Adjacent shelf")
rows = []
for j, c in enumerate(cmd[1:], 1):
    end = cmd[j+1]["issue"] if j+1 < len(cmd) else np.inf
    match = np.flatnonzero((t >= c["issue"]) & (t < end) & ((signal >= threshold) == bool(c["lit"])))
    if len(match) and match[0] > 0:
        k = match[0]
        if (signal[k-1] >= threshold) != bool(c["lit"]):
            rows.append([j, c["lit"], *(1000*(t[k-1:k+1]-c["issue"]))])
    ax.axvline(c["issue"], color="#8080bd", alpha=.4, label="SDK command issued" if j==1 else None)
ax.set(xlabel="Seconds from initial lights-off command", ylabel="Green excess (8-bit levels)", title="Vector 2.0 docked · six cube light pulses")
ax.legend(loc="lower center", ncol=3, fontsize=8)
fig.tight_layout()
fig.savefig(root / "optical-clock.png", dpi=160)
np.savetxt(root / "edges.csv", rows, delimiter=",", fmt="%.3f", header="command,lit,previous_frame_ms,first_changed_frame_ms", comments="")
