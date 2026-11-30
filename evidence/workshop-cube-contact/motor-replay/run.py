"""Force-limited replay of the SDK encoder profiles at the motor-controller input."""

import csv
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np

from simulacrum import mjcf, params
from simulacrum.robot import CONTROL_OVERRIDE, VectorSim

out = Path(__file__).resolve().parent
trace, scene = map(Path, sys.argv[1:])
rows = list(csv.reader(trace.open()))
start, finish = (
    float(next(r[0] for r in rows if r[1:3] == [tag, "roll2"]))
    for tag in ["begin", "end"]
)
fields = [0, 2, 7, 8, 10, 11, 12, 14]
states = np.array([[float(r[i]) for i in fields] for r in rows if r[1] == "state"])
observed = np.array(
    [
        [float(r[i]) for i in [0, 4, 5, 6, 7, 8, 9, 10]]
        for r in rows
        if r[1] == "seen" and r[2:4] == ["1", "2"] and r[11] == "5"
    ]
)
initial = observed[observed[:, 0] <= start][-1]
visible = observed[(observed[:, 0] >= start) & (observed[:, 0] <= finish)]


def sample(t):
    return [np.interp(t, states[:, 0], col) for col in states.T[1:]]


def rotation(q, ref):
    return np.degrees(
        2
        * np.arccos(
            np.clip(abs(q @ ref) / np.linalg.norm(q) / np.linalg.norm(ref), 0, 1)
        )
    )


class EncoderReplay(VectorSim):
    # Recorded outputs are proxy targets. Bypass command transport and trajectory
    # generation only. _write_controls still applies the stock motor physics.
    command = None

    def _delayed_command(self):
        if self.command is None:
            return super()._delayed_command()
        return self.command


def simulate(with_cube, forward_mm=0, left_mm=0, wheel_advance_s=0):
    h, _, _, x0, y0, yaw, head = sample(start)
    obstacles = [(190, 60, 22, 44, 44, 44)]
    v = params.values(params.load(model="vector_1"))
    assert mjcf.build_mjcf(v, obstacles, "free").strip() == scene.read_text().strip()
    sim = EncoderReplay(
        v,
        control_level=CONTROL_OVERRIDE,
        heading_deg=np.degrees(yaw),
        head_deg=np.degrees(head),
        lift_mm=h,
        cube="free" if with_cube else None,
        obstacles=obstacles,
    )
    if with_cube:
        cube = sim.data.joint("cube_root")
        cube.qpos[:] = [
            *((initial[1:3] - [x0, y0]) / 1000),
            initial[3] / 1000,
            *initial[4:],
        ]
        heading = np.array([np.cos(yaw), np.sin(yaw)])
        left = np.array([-heading[1], heading[0]])
        cube.qpos[:2] += (forward_mm * heading + left_mm * left) / 1000
        cube.qvel[:] = 0
        mujoco.mj_forward(sim.model, sim.data)
    sim.advance(0.25)
    xy0 = np.array(sim.pose_mm()[:2])
    if with_cube:
        ref = cube.qpos.copy()
    output = []
    forces = []
    names = [sim.model.geom(i).name for i in range(sim.model.ngeom)]
    wrench = np.zeros(6)
    nominal = with_cube and forward_mm == left_mm == wheel_advance_s == 0
    for t in np.arange(start, finish - sim.dt, sim.dt):
        h, l, r, *_, head = sample(t)
        if wheel_advance_s:
            l, r = sample(min(t + wheel_advance_s, finish))[1:3]
        sim.command = (l, r, head, mjcf.lift_angle_of_height(v, h))
        s = sim.step()
        if nominal:
            for idx, contact in enumerate(sim.data.contact):
                g1, g2 = names[contact.geom1], names[contact.geom2]
                if g1.startswith("cube_") == g2.startswith("cube_"):
                    continue
                robot, part = (g2, g1) if g1.startswith("cube_") else (g1, g2)
                if robot in ("table", "floor") or robot.startswith("obstacle"):
                    continue
                mujoco.mj_contactForce(sim.model, sim.data, idx, wrench)
                if wrench[0] > 0:
                    forces.append(
                        [
                            t - start + sim.dt,
                            robot,
                            part,
                            wrench[0],
                            contact.dist * 1000,
                        ]
                    )
        height, real_left, real_right, x, y, _, _ = sample(t + sim.dt)
        real = np.array([x - x0, y - y0])
        pos = np.array([s.x_mm, s.y_mm]) - xy0
        output.append(
            [
                t - start + sim.dt,
                height,
                s.lift_height_mm,
                *real,
                *pos,
                rotation(cube.qpos[3:], ref[3:]) if with_cube else np.nan,
                1000 * np.linalg.norm(cube.qpos[:2] - ref[:2]) if with_cube else np.nan,
                *(1000 * (cube.qpos[:2] - ref[:2]) if with_cube else [np.nan] * 2),
                *(cube.qpos[3:] if with_cube else [np.nan] * 4),
                real_left,
                real_right,
                s.left_wheel_speed_mmps,
                s.right_wheel_speed_mmps,
            ]
        )
    if nominal:
        with (out / "contacts.csv").open("w") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["sec", "robot_geom", "cube_geom", "normal_N", "gap_mm"])
            writer.writerows(forces)
    return np.array(output)


fig, axes = plt.subplots(4, 1, figsize=(8, 8.5), sharex=True)
for flag, label in [(False, "Clear table"), (True, "Free cube")]:
    a = simulate(flag)
    np.savetxt(
        out / ("motor-cube.csv" if flag else "motor-clear.csv"),
        a,
        delimiter=",",
        fmt="%.5f",
        header="sec,real_lift_mm,sim_lift_mm,real_dx_mm,real_dy_mm,sim_dx_mm,sim_dy_mm,cube_deg,cube_travel_mm,cube_dx_mm,cube_dy_mm,qw,qx,qy,qz,real_left_mmps,real_right_mmps,sim_left_mmps,sim_right_mmps",
        comments="",
    )
    axes[0].plot(a[:, 0], a[:, 2], label=label)
    axes[1].plot(a[:, 0], np.linalg.norm(a[:, 5:7], axis=1), label=label)
    if flag:
        axes[0].plot(a[:, 0], a[:, 1], "k--", label="Physical encoder")
        axes[1].plot(
            a[:, 0], np.linalg.norm(a[:, 3:5], axis=1), "k--", label="Physical odometry"
        )
        axes[2].plot(a[:, 0], a[:, 7], label=label)
        axes[3].plot(a[:, 0], a[:, 10], label=label)
    print(
        label,
        "lift RMSE, chassis XY RMSE, peak excursion, final cube rotation/travel:",
        np.mean((a[:, 1] - a[:, 2]) ** 2) ** 0.5,
        np.mean(np.sum((a[:, 3:5] - a[:, 5:7]) ** 2, axis=1)) ** 0.5,
        np.linalg.norm(a[:, 5:7], axis=1).max(),
        a[-1, 7:9],
    )
axes[2].scatter(
    visible[:, 0] - start,
    [rotation(q, initial[4:]) for q in visible[:, 4:]],
    s=13,
    c="black",
    label="Physical marker",
)
axes[3].scatter(
    visible[:, 0] - start,
    visible[:, 2] - initial[2],
    s=13,
    c="black",
    label="Physical marker",
)
for ax, y in zip(
    axes,
    [
        "Lift height (mm)",
        "Chassis excursion (mm)",
        "Cube rotation (°)",
        "Cube world ΔY (mm)",
    ],
):
    ax.set_ylabel(y)
    ax.legend(fontsize=8)
axes[3].set_xlabel("Seconds from roll command")
fig.tight_layout()
fig.savefig(out / "motor-replay.png", dpi=160)

actual = visible[-1]
physical_shift = actual[1:3] - initial[1:3]
with (out / "placement.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        [
            "forward_offset_mm",
            "left_offset_mm",
            "cube_rotation_deg",
            "cube_dx_mm",
            "cube_dy_mm",
            "position_change_error_mm",
            "final_orientation_error_deg",
        ]
    )
    for forward, left in [(0, 0), (-2, 0), (2, 0), (0, -2), (0, 2)]:
        trial = a if not (forward or left) else simulate(True, forward, left)
        end = trial[-1]
        writer.writerow(
            [
                forward,
                left,
                *np.round(
                    [
                        end[7],
                        end[9],
                        end[10],
                        np.linalg.norm(end[9:11] - physical_shift),
                        rotation(end[11:15], actual[4:]),
                    ],
                    3,
                ),
            ]
        )
print("Physical dx, dy (mm):", physical_shift, "orientation (wxyz):", actual[4:])

fig, ax = plt.subplots(2, 1, sharex=True, figsize=(8, 5))
for i, label in enumerate(["Left", "Right"]):
    ax[i].plot(a[:, 0], a[:, 15 + i], label="Physical wheel encoder")
    ax[i].plot(a[:, 0], a[:, 17 + i], label="Simulated wheel encoder")
    ax[i].axvline(
        2.53, color="grey", linestyle=":", label="First sampled simulated contact"
    )
    ax[i].set_ylabel(label + " speed (mm/s)")
    ax[i].legend(fontsize=8)
ax[-1].set_xlabel("Seconds from roll command")
fig.tight_layout()
fig.savefig(out / "wheel-tracking.png", dpi=150)


# Fit only on unloaded approach samples, up to 2.25 s + 0.25 s
# (the first nominal contact sampled in the preceding replay is at 2.53 s).
clear = np.loadtxt(out / "motor-clear.csv", delimiter=",", skiprows=1)
approach = (clear[:, 0] >= 1.15) & (clear[:, 0] <= 2.25)
approach_times = clear[approach, 0]


def fit_error(advance):
    predicted = np.column_stack(
        [
            np.interp(approach_times + advance, clear[:, 0], clear[:, i])
            for i in (17, 18)
        ]
    )
    return np.sqrt(np.mean((predicted - clear[approach, 15:17]) ** 2))


advances = np.arange(51) * 0.005
advance = advances[np.argmin([fit_error(dt) for dt in advances])]
adjusted = simulate(True, wheel_advance_s=advance)
retreat = (a[:, 0] >= 3.15) & (a[:, 0] <= 5.05)
with (out / "advance-results.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        [
            "advance_s",
            "approach_wheel_rmse_mmps",
            "retreat_wheel_rmse_mmps",
            "retreat_chassis_xy_rmse_mm",
            "final_cube_rotation_deg",
            "cube_travel_mm",
            "cube_displacement_vector_error_mm",
            "cube_orientation_error_deg",
        ]
    )
    for dt, trial in [(0, a), (advance, adjusted)]:
        err = trial[:, 17:19] - trial[:, 15:17]
        xyerr = trial[:, 3:5] - trial[:, 5:7]
        writer.writerow(
            [
                dt,
                np.sqrt(np.mean(err[approach] ** 2)),
                np.sqrt(np.mean(err[retreat] ** 2)),
                np.sqrt(np.mean(np.sum(xyerr[retreat] ** 2, axis=1))),
                *trial[-1, 7:9],
                np.linalg.norm(trial[-1, 9:11] - physical_shift),
                rotation(trial[-1, 11:15], actual[4:]),
            ]
        )
fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
for trial, label in [
    (a, "Original replay"),
    (adjusted, f"Wheel inputs advanced {advance * 1000:.0f} ms"),
]:
    axes[0].plot(trial[:, 0], trial[:, 17:19].mean(axis=1), label=label)
    axes[1].plot(trial[:, 0], trial[:, 6], label=label)
    axes[2].plot(trial[:, 0], trial[:, 10], label=label)
axes[0].plot(a[:, 0], a[:, 15:17].mean(axis=1), "k--", label="Physical encoder")
axes[1].plot(a[:, 0], a[:, 4], "k--", label="Physical odometry")
axes[2].scatter(
    visible[:, 0] - start,
    visible[:, 2] - initial[2],
    color="black",
    s=14,
    label="Physical marker",
)
for ax, label in zip(
    axes, ["Mean wheel speed (mm/s)", "Chassis ΔY (mm)", "Cube ΔY (mm)"]
):
    ax.axvspan(3.15, 5.05, color="gray", alpha=0.10)
    ax.set_ylabel(label)
    ax.legend(fontsize=8)
axes[2].set_xlabel("Seconds from command · gray band is held-out retreat")
fig.tight_layout()
fig.savefig(out / "advance.png", dpi=150)

# Split the reverse stroke into acceleration, sustained motion and braking.
# The windows are shared by both simulations and use the physical clock.
with (out / "retreat-phases.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        [
            "advance_s",
            "start_s",
            "end_s",
            "mean_wheel_speed_rmse_mmps",
            "chassis_dy_during_window_mm",
            "physical_dy_during_window_mm",
            "ending_chassis_dy_error_mm",
        ]
    )
    for dt, trial in [(0, a), (advance, adjusted)]:
        for lo, hi in [(3.15, 3.8), (3.8, 4.5), (4.5, 5.05)]:
            part = trial[(trial[:, 0] >= lo - 1e-8) & (trial[:, 0] <= hi + 1e-8)]
            error = part[:, 17:19].mean(axis=1) - part[:, 15:17].mean(axis=1)
            writer.writerow(
                [
                    dt,
                    lo,
                    hi,
                    np.sqrt(np.mean(error**2)),
                    part[-1, 6] - part[0, 6],
                    part[-1, 4] - part[0, 4],
                    part[-1, 6] - part[-1, 4],
                ]
            )

# Paired clear-table replays separate contact-induced chassis motion from the input change.
adjusted_clear = simulate(False, wheel_advance_s=advance)
with (out / "contact-displacement.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        [
            "advance_s",
            "sec",
            "free_cube_y_mm",
            "clear_y_mm",
            "physical_odom_y_mm",
            "contact_difference_y_mm",
        ]
    )
    for dt, loaded, unloaded in [(0, a, clear), (advance, adjusted, adjusted_clear)]:
        for sec in [2, 2.525, 3.15, 3.8, 4.5, 5.05]:
            index = np.abs(loaded[:, 0] - sec).argmin()
            y = loaded[index, 6]
            writer.writerow(
                [
                    dt,
                    sec,
                    y,
                    unloaded[index, 6],
                    loaded[index, 4],
                    y - unloaded[index, 6],
                ]
            )
