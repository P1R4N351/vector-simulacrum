"""Bound the release mismatch even allowing arbitrary rigid sensor mounting."""
import csv
import gzip
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

base = Path(__file__).resolve().parent


def read(path):
    with gzip.open(base / path, "rt") as stream:
        return list(csv.DictReader(stream))


def xyz(rows):
    return np.asarray([[float(row[a]) for a in "xyz"] for row in rows]) / 8192


def fit_rotation(sim, real):
    u, _, vt = np.linalg.svd(sim.T @ real)
    sign = np.linalg.det(u @ vt)
    return u @ np.diag([1, 1, np.sign(sign)]) @ vt


def rms(delta):
    return np.sqrt(np.mean(delta**2))


groups = defaultdict(list)
for row in read("packets.csv.gz"):
    key = (row["run"], *(int(row["chip_" + a + "_mm"]) for a in "xyz"), int(row["phase_ms"]))
    groups[key].append(row)

fig, axes = plt.subplots(1, 2, figsize=(9, 4), sharey=True, layout="constrained")
results = []
for ax, (name, path, stamp, slot) in zip(axes, [
    ("shelf", "../S22B/cube.csv.gz", 37.020336, 1),
    ("pickup", "../../R5/cube.csv.gz", 39.980848, 0),
]):
    observed = read(path)
    i = next(i for i, r in enumerate(observed) if float(r["sec"]) == stamp and int(r["slot"]) == slot)
    target = xyz(observed[i:i+10])
    cases = []
    for key, rows in groups.items():
        if key[0] != name:
            continue
        values = xyz(rows)
        for i in range(slot, len(values)-9, 3):
            if max(np.linalg.norm(values[i:i+2], axis=1)) >= 0.05:
                continue
            sim = values[i:i+10]
            rotation = fit_rotation(sim[2:5], target[2:5])
            rotated = sim @ rotation
            cases.append((rms(rotated[2:5]-target[2:5]), key, sim))
            results.append((*key, rms(sim[2:5]-target[2:5]), cases[-1][0],
                            rms(rotated[5:]-target[5:]), rms(sim[5:]-target[5:])))
    assert len(cases) == 54
    best = min(cases, key=lambda c: c[0])
    if name == "shelf":
        shelf_site = best[1][1:4]
        shelf_rotation = fit_rotation(best[2][2:5], target[2:5])
    else:
        transfer = [(key[-1], sim) for _, key, sim in cases if key[1:4] == shelf_site]
        assert len(transfer) == 2
        fig_transfer, panels = plt.subplots(2, 3, figsize=(10, 6), sharex=True, sharey=True,
                                            layout="constrained")
        with (base / "axis-transfer.csv").open("w") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["pickup_phase_ms","impact_original_g","impact_frozen_g",
                             "following_original_g","following_frozen_g"])
            for row, (phase, sim) in zip(panels, sorted(transfer, key=lambda item: item[0])):
                rotated = sim @ shelf_rotation
                writer.writerow([phase, rms(sim[2:5]-target[2:5]), rms(rotated[2:5]-target[2:5]),
                                 rms(sim[5:]-target[5:]), rms(rotated[5:]-target[5:])])
                for axis, panel in enumerate(row):
                    for data, style, label in [(target, "ko-", "Recorded"), (sim, ".--", "Original"),
                                               (rotated, ".-", "Shelf mounting")]:
                        panel.plot(np.arange(1, 11), data[:,axis], style, label=label)
                    panel.set_title(f"Pickup · {phase} ms · {'XYZ'[axis]}")
                    panel.axvline(5.5, color="gray", ls=":")
                row[0].set_ylabel("Specific force (g)")
        panels[0,0].legend(fontsize=8)
        fig_transfer.supxlabel("Cube sample")
        fig_transfer.savefig(base / "axis-transfer.png", dpi=150)
    norms = np.stack([np.linalg.norm(c[2], axis=1) for c in cases])
    x = np.arange(1, 11)
    ax.fill_between(x, norms.min(0), norms.max(0), color="lightgray", label="All qualifying simulations")
    ax.plot(x, np.linalg.norm(best[2], axis=1), ".--", label="Lowest rotated XYZ error")
    ax.plot(x, np.linalg.norm(target, axis=1), "ko-", label="Recorded cube")
    ax.axvline(5.5, color="gray", ls=":")
    ax.set(title=name.capitalize(), xlabel="Sample (6–10 held out)", xticks=x)
    print(name, best[:2], next(r[5:] for r in results if r[:5] == best[1]))
axes[0].set_ylabel("Specific-force magnitude (g)")
axes[0].legend(fontsize=8)
fig.savefig(base / "axis-fit.png", dpi=150)
with (base / "axis-fit.csv").open("w") as stream:
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(["run","x_mm","y_mm","z_mm","phase_ms","impact_original_g","impact_rotated_g",
                     "following_rotated_g","following_original_g"])
    writer.writerows(results)
