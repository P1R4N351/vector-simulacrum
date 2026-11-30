"""Record forces on the free cube from the robot, expressed in world axes."""
from collections import defaultdict
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np


class CubeContacts:
    def __init__(self, model):
        self.names = [model.geom(i).name for i in range(model.ngeom)]
        self.rows = []

    def sample(self, data, seconds, lift_height):
        groups = defaultdict(lambda: np.zeros(5))
        wrench = np.zeros(6)
        for index, contact in enumerate(data.contact):
            a, b = self.names[contact.geom1], self.names[contact.geom2]
            if a.startswith('cube_') == b.startswith('cube_'):
                continue
            cube_first = a.startswith('cube_')
            robot, cube = (b, a) if cube_first else (a, b)
            if robot in ('floor', 'table') or robot.startswith('obstacle'):
                continue
            mujoco.mj_contactForce(data.model, data, index, wrench)
            if wrench[0] <= 0:
                continue
            world = contact.frame.reshape(3, 3).T @ wrench[:3]
            if cube_first:
                world = -world
            part = 'hook' if robot.startswith('fork_hook') else robot
            material = 'rubber' if cube.startswith('cube_rubber') else 'shell'
            group = groups[(part, material)]
            group[:3] += world
            group[3] += wrench[0]
            group[4] = min(group[4], contact.dist * 1000)
        for (part, material), forces in groups.items():
            self.rows.append([seconds, lift_height, part, material, *forces])

    def save(self, folder, time, lift):
        with (folder / 'forces.csv').open('w') as f:
            writer = csv.writer(f, lineterminator='\n')
            writer.writerow('sec lift_mm part material fx_N fy_N fz_N normal_N min_signed_gap_mm'.split())
            writer.writerows(self.rows)
        fig, axes = plt.subplots(3, 1, figsize=(9, 6), sharex=True)
        axes[0].plot(time, lift, color='#395d74')
        axes[0].set_ylabel('Lift (mm)')
        for part in sorted({row[2] for row in self.rows}):
            total = np.zeros((len(time), 2))
            for sec, _, geom, _, fx, fy, fz, normal, _ in self.rows:
                if part == geom:
                    total[np.searchsorted(time,sec)] += (fz, normal)
            for j in range(2):
                axes[j+1].plot(time, total[:,j], label=part)
        axes[1].set_ylabel('Upward force (N)')
        axes[2].set_ylabel('Normal load (N)')
        axes[2].set_xlabel('Seconds from roll command')
        axes[1].legend(fontsize=8,ncol=3)
        axes[0].set_title('Measured lift and simulated robot forces on the cube')
        fig.tight_layout()
        fig.savefig(folder / 'contact-forces.png', dpi=160)
