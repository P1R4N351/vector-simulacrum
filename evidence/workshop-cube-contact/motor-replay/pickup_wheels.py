"""Offline wheel-system inversion on a clear table, restricted to visible approach."""

import csv
import matplotlib.pyplot as plt
import numpy as np

from pickup_replay import before, begin, carrying, event, out, replay, state, target
from range_residual import components

marker = before[0]
stop = before[-1, 0]
clear = replay(marker, clear=True, end=stop)
times = clear[:, 0]
dt = times[1] - times[0]


def recorded(times, cols):
    return np.column_stack([np.interp(times, state[:, 0], state[:, i]) for i in cols])


desired = recorded(times, (2, 3))
original = recorded(times - dt, (2, 3))
inputs = original.copy()
history = []
best_error = np.inf
# Anticipate the previously observed motor/encoder response and damp the update.
# Fade corrections to zero at the approach boundary to rejoin the original inputs.
lead = 0.15
fade = np.clip((stop - times) / 0.15, 0, 1)
for iteration in range(9):
    measured = (
        replay(marker, clear=True, end=stop, wheel_inputs=inputs)[:, 1:3]
        if iteration
        else clear[:, 1:3]
    )
    residual = desired - measured
    score = np.sqrt(np.mean(residual**2))
    history.append([iteration, score, np.max(abs(inputs))])
    if score < best_error:
        best_error = score
        best_inputs = inputs.copy()
        best_iteration = iteration
    update = np.column_stack(
        [np.interp(times + lead, times, col, right=0) for col in residual.T]
    )
    inputs = np.clip(inputs + 0.35 * update * fade[:, None], -100, 100)

np.savetxt(
    out / "pickup-wheel-fit.csv",
    history,
    delimiter=",",
    header="iteration,clear_approach_wheel_rmse_mmps,peak_command_mmps",
    comments="",
)
fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
with (out / "pickup-wheel-transfer.csv").open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        [
            "iteration",
            "loaded_approach_wheel_rmse_mmps",
            "last_sighting_chassis_forward_error_mm",
            "last_sighting_cube_forward_error_mm",
            "minimum_carry_center_z_mm",
            "placement_error_mm",
        ]
    )
    for iteration, commands, label in [
        (0, None, "Original"),
        (best_iteration, best_inputs, "Clear-table fit"),
    ]:
        traj = replay(marker, wheel_inputs=commands)
        approach = traj[: len(times)]
        np.testing.assert_allclose(approach[:, 0], times)
        last = np.array([np.interp(stop, traj[:, 0], col) for col in traj.T])
        real_xy = recorded([stop], (4, 5))
        real_yaw = recorded([stop], (6,))[:, 0]
        chassis = components(real_xy - last[2:4], real_yaw)[0, 0]
        estimated = components(np.array([last[4:6] - last[2:4]]), np.array([last[11]]))[
            0
        ]
        observed = components(before[-1:, 1:3] - real_xy, real_yaw)[0]
        held = traj[
            (traj[:, 0] >= carrying.min()) & (traj[:, 0] < event("begin", "place"))
        ]
        placement = traj[np.argmin(abs(traj[:, 0] - target[0])), 4:6]
        w.writerow(
            [
                iteration,
                np.sqrt(np.mean((approach[:, 12:14] - desired) ** 2)),
                chassis,
                estimated[0] - observed[0],
                held[:, 6].min(),
                np.linalg.norm(placement - target[1:3]),
            ]
        )
        for ax, values in zip(
            axes, [traj[:, 12:14].mean(axis=1), traj[:, 3], traj[:, 6]]
        ):
            ax.plot(traj[:, 0] - begin, values, label=label)
physical = state[(state[:, 0] >= marker[0]) & (state[:, 0] <= event("end", "place"))]
axes[0].plot(
    physical[:, 0] - begin,
    physical[:, 2:4].mean(axis=1),
    "k--",
    label="Physical wheels",
)
axes[1].plot(physical[:, 0] - begin, physical[:, 5], "k--", label="Physical odometry")
axes[2].scatter(
    before[:, 0] - begin, before[:, 3], c="k", s=12, label="Physical marker"
)
axes[2].scatter(target[0] - begin, target[3], c="k", s=12)
for ax, y in zip(
    axes, ["Mean wheel speed (mm/s)", "Chassis world Y (mm)", "Cube center Z (mm)"]
):
    ax.axvline(stop - begin, c="gray", ls=":")
    ax.set_ylabel(y)
    ax.legend(fontsize=8)
axes[-1].set_xlabel("Time from pickup command (s) · dotted line ends input correction")


# Retrospective placement control. Keep the robot initialization and cube
# orientation fixed; vary only the initially assumed horizontal cube center.
with (out / "pickup-wheel-cross.csv").open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        [
            "init_cube_xy_from",
            "wheel_fit_iteration",
            "min_carry_z_mm",
            "cube_forward_of_crossbar_at_40mm",
            "cube_left_of_crossbar_at_40mm",
            "placement_error_mm",
        ]
    )
    for obs in [before[0], before[-1]]:
        initial = marker.copy()
        initial[1:3] = obs[1:3]
        for it, commands in [(0, None), (best_iteration, best_inputs)]:
            traj = replay(initial, wheel_inputs=commands)
            held = traj[
                (traj[:, 0] >= carrying.min()) & (traj[:, 0] < event("begin", "place"))
            ]
            if it == best_iteration and obs[0] == before[-1, 0]:
                for ax, values in zip(
                    axes, [traj[:, 12:14].mean(axis=1), traj[:, 3], traj[:, 6]]
                ):
                    ax.plot(
                        traj[:, 0] - begin,
                        values,
                        ls=":",
                        label="Wheel fit + final marker XY",
                    )
                    ax.legend(fontsize=8)
            raised = traj[traj[:, 1] > 40][0]
            placed_xy = traj[np.argmin(abs(traj[:, 0] - target[0])), 4:6]
            w.writerow(
                [
                    obs[0],
                    it,
                    held[:, 6].min(),
                    *raised[7:9],
                    np.linalg.norm(placed_xy - target[1:3]),
                ]
            )

fig.tight_layout()
fig.savefig(out / "pickup-wheel-transfer.png", dpi=150)
