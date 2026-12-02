"""Compare a held-out still capture with independent, equal-length simulated captures."""
import csv
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent / 'unit3-cube-accelerometer'))
from stationary_noise import CubeAccelerometer, observations, scatter, step, v

# Freeze the input pose using the earlier reference recording.
force = observations('resting').mean(axis=(0, 1))
data = np.loadtxt(here / 'cube-rest-packets.csv', delimiter=',', skiprows=1)
packets = data[:, 1:].reshape(-1, 3, 3) / v['cube_accel_counts_per_g']
observed = scatter(packets)
predictions = []
for seed in range(64):
    chip = CubeAccelerometer(v, step, seed=seed)
    chip.reset(force, 0.)
    tick = 0
    while len(chip.messages) < len(packets):
        tick += 1
        chip.step(tick * step, force)
    samples = np.stack([np.frombuffer(payload[2:], dtype='<i2').reshape(3, 3)
                        for _, payload in chip.messages]) / v['cube_accel_counts_per_g']
    predictions.append(scatter(samples))
lo, median, hi = np.quantile(predictions, [.025, .5, .975], axis=0)
with (here / 'cube-rest-comparison.csv').open('w') as file:
    writer = csv.writer(file, lineterminator='\n')
    writer.writerow(['axis', 'observed_mg', 'median_sim_mg', 'sim_p025', 'sim_p975'])
    writer.writerows(zip('XYZ', observed, median, lo, hi))
fig, ax = plt.subplots(figsize=(6, 3.6), layout='constrained')
ax.errorbar(np.arange(3)-.05, median, yerr=[median-lo, hi-median], fmt='o', capsize=5,
            label='Simulation (central 95% of 64 runs)')
ax.scatter(np.arange(3)+.05, observed, marker='x', s=60, label='Recorded cube')
ax.set(xticks=range(3), xticklabels=list('XYZ'), ylabel='Within-packet RMS noise (mg)',
       title=f'Stationary cube · {len(packets)} packets per run')
ax.legend()
fig.savefig(here / 'cube-rest-comparison.png', dpi=160)
print(len(packets), data[-1,0]-data[0,0], observed, median, lo, hi)

# Non-overlapping blocks reveal whether a single stationary noise level is plausible.
fig, axes = plt.subplots(3, 1, sharex=True, figsize=(7, 5), layout='constrained')
windows = np.array_split(np.arange(len(packets)), 9)
centers = [data[index, 0].mean() for index in windows]
block_scatter = np.stack([scatter(packets[index]) for index in windows])
for axis, ax in enumerate(axes):
    ax.plot(centers, block_scatter[:, axis], 'o-', label='Recorded block')
    ax.axhline(median[axis], ls='--', color='gray', label='Frozen model, full-run median')
    ax.set_ylabel('XYZ'[axis]+' (mg)')
axes[0].legend()
axes[0].set_title('Within-packet noise across the stationary capture')
axes[-1].set_xlabel('Cube packet receipt time (s)')
fig.savefig(here / 'cube-rest-timeline.png', dpi=160)
