"""Predict cube acceleration from heading during the paired loaded turns."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parent
with (root / "action-times.csv").open() as stream:
    events = list(csv.DictReader(stream))
def starts(action):
    return [float(row["pod_unix_s"]) for row in events
            if row["event"] == "begin" and row["action"] == action]

pickup, = starts("pickup")
out, back = starts("turn loaded")
end, = starts("place")
pose = np.genfromtxt(root / "pickup-path.csv", delimiter=",", names=True)
clock = pose["time_s"] - (out - pickup)
assert len(np.unique(pose["origin_id"])) == 1 and np.all(np.diff(clock) > 0)
yaw = np.unwrap(pose["yaw_rad"])
cube = np.genfromtxt(root / "pickup.csv", delimiter=",", names=True).reshape(-1, 3)
assert np.all(cube["slot"] == [0, 1, 2])
t = cube["pod_rx_unix_ns"][:, 0] * 1e-9 - out
obs = np.column_stack([cube[k + "_counts"].mean(axis=1) for k in "xyz"]) / 8192
gravity = np.median(obs[(t >= -1.7) & (t <= -.2)], axis=0)
select = (t >= 0) & (t < end - out)
obs, t = obs[select], t[select]
vertical = gravity / np.linalg.norm(gravity)
axis = np.cross(vertical, [0, 1, 0])
axis /= np.linalg.norm(axis)
basis = np.stack([axis, np.cross(vertical, axis)])
measured = (obs - gravity) @ basis.T
train = t < back - out
fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 5), layout="constrained")
rows = []
for width in (.32, .48, .64):
    deriv = []
    for stamp in t:
        dt = clock - stamp
        near = abs(dt) <= width / 2
        assert near.sum() >= 3
        c = np.polynomial.polynomial.polyfit(dt[near], yaw[near], 2)
        deriv.append((c[1], 2*c[2]))
    omega, alpha = np.array(deriv).T
    for radius in (0, 30, 50, 70):
        rigid = radius / 9806.65 * np.column_stack([-omega**2, alpha])
        # The pre-turn gravity vector fixes tilt, leaving one unknown azimuth.
        u, _, vt = np.linalg.svd(rigid[train].T @ measured[train])
        rotation = u @ np.diag([1, np.linalg.det(u @ vt)]) @ vt
        pred = rigid @ rotation
        for label, mask in (("outward", train), ("return", ~train)):
            residual = obs[mask] - gravity - pred[mask] @ basis
            rms = np.sqrt(np.mean(np.sum(residual**2, axis=1))) * 1000
            rows.append([width, radius, label, sum(mask), rms])
        if width == .48 and radius == 50:
            for i, ax in enumerate(axes):
                ax.plot(t, 1000*measured[:, i], "k.-", label="Cube packets")
                ax.plot(t, 1000*pred[:, i], label="50 mm rigid offset")
                ax.axhline(0, color=".5", ls=":", label="Static prediction")
                ax.axvline(back-out, color=".5", ls="--")
                ax.set_ylabel(f"Horizontal {i+1} (mg)")
axes[0].legend(ncol=3)
axes[-1].set_xlabel("Seconds since outward command  •  dashed line starts held-out return")
fig.savefig(root / "yaw-transfer.png", dpi=150)
with (root / "yaw-transfer.csv").open("w") as stream:
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(["fit_window_s", "radius_mm", "turn", "packets", "vector_rms_mg"])
    writer.writerows(rows)
