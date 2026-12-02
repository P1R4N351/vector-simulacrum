"""Partition the body-frame range residual exactly in the measured heading frame."""

import csv
import matplotlib.pyplot as plt
import numpy as np


def components(delta, yaw):
    x, y = delta.T
    return np.column_stack(
        (x * np.cos(yaw) + y * np.sin(yaw), y * np.cos(yaw) - x * np.sin(yaw))
    )


def sample_xy(times, rows, columns):
    return np.column_stack([np.interp(times, rows[:, 0], rows[:, i]) for i in columns])


def save_breakdown(out, traj, state, sightings, begin):
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
    names = ["chassis", "cube", "heading", "total"]
    with (out / "range-residual.csv").open("w") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            [
                "marker_receipt_s",
                "delay_s",
                *[f"{n}_{axis}_mm" for n in names for axis in ["forward", "left"]],
            ]
        )
        for delay in (0.0, 0.05, 0.10):
            obs = sightings[sightings[:, 0] - delay >= traj[0, 0]]
            t = obs[:, 0] - delay
            actual_xy = sample_xy(t, state, (4, 5))
            actual_yaw = np.interp(t, state[:, 0], np.unwrap(state[:, 6]))
            sim_xy = sample_xy(t, traj, (2, 3))
            sim_cube = sample_xy(t, traj, (4, 5))
            sim_yaw = np.interp(t, traj[:, 0], np.unwrap(traj[:, 11]))
            delta = sim_cube - sim_xy
            chassis = components(actual_xy - sim_xy, actual_yaw)
            cube = components(sim_cube - obs[:, 1:3], actual_yaw)
            heading = components(delta, sim_yaw) - components(delta, actual_yaw)
            total = components(delta, sim_yaw) - components(
                obs[:, 1:3] - actual_xy, actual_yaw
            )
            np.testing.assert_allclose(
                chassis + cube + heading, total, rtol=0, atol=1e-10
            )
            parts = (chassis, cube, heading, total)
            writer.writerows(
                np.column_stack((obs[:, 0], np.full(len(obs), delay), *parts))
            )
            if delay == 0:
                for axis, label in enumerate(["Forward error (mm)", "Left error (mm)"]):
                    for name, part in zip(names, parts):
                        axes[axis].plot(t - begin, part[:, axis], ".-", label=name)
                    axes[axis].axhline(0, color="gray", linewidth=0.5)
                    axes[axis].set_ylabel(label)
                    axes[axis].legend(ncol=4, fontsize=8)
    axes[-1].set_xlabel("Seconds after pickup command · recorded marker sightings")
    fig.tight_layout()
    fig.savefig(out / "range-residual.png", dpi=150)
