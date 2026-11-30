"""Independent transfer check from marker reacquisition through pickup and placement."""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np

from encoder_replay import EncoderReplay
from range_residual import components as body_coordinates, save_breakdown
from simulacrum import mjcf, params
from simulacrum.robot import CONTROL_OVERRIDE

out = Path(__file__).resolve().parent
repo = out.parents[2]
rows = list(csv.reader((out.parent / "trace.csv").open()))


def event(kind, name):
    return float(next(row[0] for row in rows if row[1:3] == [kind, name]))


begin, placed = event("begin", "pickup1"), event("end", "place")
markers = np.array(
    [
        [float(row[k]) for k in [0, 4, 5, 6, 7, 8, 9, 10]]
        for row in rows
        if row[1:4] == ["seen", "1", "2"]
        and row[11] == "5"
        and begin < float(row[0]) <= placed
    ]
)
state = np.array(
    [
        [float(row[k]) for k in [0, 2, 7, 8, 10, 11, 12, 14, 6]]
        for row in rows
        if row[1] == "state" and row[13] == "5"
    ]
)
before = markers[markers[:, 0] < event("end", "pickup1")]
target = markers[-1]
carrying = state[
    (state[:, 0] >= begin) & (state[:, 0] <= placed) & (state[:, -1] == 1), 0
]
v = params.values(params.load(model="vector_1"))
obstacles = [(190, 60, 22, 44, 44, 44)]
assert (
    mjcf.build_mjcf(v, obstacles, "free").strip()
    == (repo / "web/public/robot/vector-free.xml").read_text().strip()
)


def sample(t):
    return [np.interp(t, state[:, 0], col) for col in state.T[1:-1]]


def replay(marker, forward_mm=0.0, left_mm=0.0):
    start, *xyzquat = marker
    height, _, _, x0, y0, yaw, head = sample(start)
    sim = EncoderReplay(
        v,
        control_level=CONTROL_OVERRIDE,
        start_xy_mm=(
            forward_mm * np.cos(yaw) - left_mm * np.sin(yaw),
            forward_mm * np.sin(yaw) + left_mm * np.cos(yaw),
        ),
        heading_deg=np.degrees(yaw),
        head_deg=np.degrees(head),
        lift_mm=height,
        cube="free",
        obstacles=obstacles,
    )
    cube = sim.data.joint("cube_root")
    cube.qpos[:] = [
        *((np.array(xyzquat[:2]) - [x0, y0]) / 1000),
        xyzquat[2] / 1000,
        *xyzquat[3:],
    ]
    cube.qvel[:] = 0
    mujoco.mj_forward(sim.model, sim.data)
    sim.advance(0.25)
    result = []
    names = [sim.model.geom(i).name for i in range(sim.model.ngeom)]
    fork = sim.data.geom("lift_fork_geom")
    wrench = np.zeros(6)
    for t in np.arange(start, placed - sim.dt, sim.dt):
        height, l, r, _, _, _, head = sample(t)
        sim.command = (l, r, head, mjcf.lift_angle_of_height(v, height))
        s = sim.step()
        forward = np.array([np.cos(sim._yaw()), np.sin(sim._yaw())])
        delta = (cube.qpos[:2] - fork.xpos[:2]) * 1000
        loads = [0.0, 0.0]
        for index, contact in enumerate(sim.data.contact):
            g1, g2 = names[contact.geom1], names[contact.geom2]
            if g2.startswith("cube_"):
                g1, g2 = g2, g1
            if g1.startswith("cube_") and g2.startswith("fork_hook_"):
                mujoco.mj_contactForce(sim.model, sim.data, index, wrench)
                loads[int(g2.endswith("_right"))] += wrench[0]
        result.append(
            [
                t + sim.dt,
                s.lift_height_mm,
                s.x_mm + x0,
                s.y_mm + y0,
                cube.qpos[0] * 1000 + x0,
                cube.qpos[1] * 1000 + y0,
                cube.qpos[2] * 1000,
                delta @ forward,
                delta @ [-forward[1], forward[0]],
                *loads,
                s.pose_angle_rad,
            ]
        )
    return np.array(result)


fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
records = []
for label, marker in [
    ("First sighting", before[0]),
    ("Middle sighting", before[len(before) // 2]),
    ("Last sighting", before[-1]),
]:
    traj = replay(marker)
    held = traj[(traj[:, 0] >= carrying.min()) & (traj[:, 0] < event("begin", "place"))]
    observed = traj[np.argmin(abs(traj[:, 0] - target[0]))]
    records.append(
        [
            label,
            marker[0],
            traj[:, 6].max(),
            held[:, 6].min(),
            held[:, 6].max(),
            *observed[4:7],
            np.linalg.norm(observed[4:6] - target[1:3]),
        ]
    )
    for ax, col in zip(axes, [1, 3, 6]):
        ax.plot(traj[:, 0] - begin, traj[:, col], label=label)
active = state[(state[:, 0] >= before[0, 0]) & (state[:, 0] <= placed)]
for ax, col in zip(axes[:2], [1, 5]):
    ax.plot(
        active[:, 0] - begin,
        active[:, col],
        "k--",
        label="Physical encoder" if col == 1 else "Physical odometry",
    )
axes[2].scatter(
    markers[:, 0] - begin, markers[:, 3], s=15, c="black", label="Physical marker"
)
for ax, title in zip(axes, ["Lift (mm)", "Chassis world Y (mm)", "Cube center Z (mm)"]):
    ax.axvspan(
        carrying.min() - begin,
        carrying.max() - begin,
        color="gray",
        alpha=0.13,
        label="SDK carried ID",
    )
    ax.set_ylabel(title)
    ax.legend(fontsize=7, ncol=2)
axes[-1].set_xlabel("Seconds after pickup command")
fig.tight_layout()
fig.savefig(out / "pickup.png", dpi=150)
with (out / "pickup-scores.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        "start_marker time_s peak_z_mm pre_place_carry_min_z_mm pre_place_carry_max_z_mm placed_x_mm placed_y_mm placed_z_mm placement_xy_error_mm".split()
    )
    writer.writerows(records)
print(
    "Physical placement",
    target[:4],
    "SDK carry interval",
    carrying.min(),
    carrying.max(),
)

# Cross the earliest and latest observed cube poses with both robot start times.
# The off-diagonal pairs are counterfactual placement controls.
with (out / "pickup-cross.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        [
            "robot_time_s",
            "cube_marker_time_s",
            "min_z_while_carrying_before_place_mm",
            "placement_xy_error_mm",
        ]
    )
    for start_marker in (before[0], before[-1]):
        for pose_marker in (before[0], before[-1]):
            traj = replay(np.r_[start_marker[0], pose_marker[1:]])
            held = traj[
                (traj[:, 0] >= carrying.min()) & (traj[:, 0] < event("begin", "place"))
            ]
            observed = traj[np.argmin(abs(traj[:, 0] - target[0]))]
            writer.writerow(
                [
                    start_marker[0],
                    pose_marker[0],
                    held[:, 6].min(),
                    np.linalg.norm(observed[4:6] - target[1:3]),
                ]
            )


def summarize_offsets(traj):
    raised = traj[traj[:, 1] > 40][0]
    held = traj[(traj[:, 0] >= carrying.min()) & (traj[:, 0] < event("begin", "place"))]
    return [raised[7], raised[8], held[:, 6].min(), *held[:, 9:11].mean(axis=0)]


# The first observation initializes the cube. All other sightings are reserved
# for comparison. Interpolate odometry and simulated pose at the same clock.
sightings = before[1:]
split = len(sightings) // 2


def relative_vectors(traj, delay):
    times = sightings[:, 0] - delay
    # Do not extend the replay or the marker series beyond the captured range.
    valid = times >= traj[0, 0]
    times = times[valid]
    obs = sightings[valid]
    xy = np.column_stack([np.interp(times, state[:, 0], state[:, i]) for i in (4, 5)])
    yaw = np.interp(times, state[:, 0], np.unwrap(state[:, 6]))
    measured = body_coordinates(obs[:, 1:3] - xy, yaw)
    delta = np.column_stack(
        [np.interp(times, traj[:, 0], traj[:, i + 2] - traj[:, i]) for i in (2, 3)]
    )
    predicted = body_coordinates(
        delta, np.interp(times, traj[:, 0], np.unwrap(traj[:, 11]))
    )
    return measured, predicted, np.flatnonzero(valid)


marker_rows = []
curves = {}
offsets = (-8.0, -4.0, 0.0, 4.0, 8.0)
matrix = np.zeros((len(offsets), len(offsets)))
with (out / "pickup-offsets.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        [
            "start",
            "forward_mm",
            "left_mm",
            "cube_forward_of_crossbar_at_40mm",
            "cube_left_of_crossbar_at_40mm",
            "min_carry_center_z_mm",
            "mean_left_hook_normal_N",
            "mean_right_hook_normal_N",
        ]
    )
    for i, forward in enumerate(offsets):
        for j, left in enumerate(offsets):
            traj = replay(before[0], forward, left)
            if forward == left == 0:
                save_breakdown(out, traj, state, sightings, begin)
            result = summarize_offsets(traj)
            for delay in (0.0, 0.05, 0.10):
                obs, pred, indices = relative_vectors(traj, delay)
                diff = pred - obs
                parts = [diff[indices < split], diff[indices >= split]]
                scores = [np.sqrt(np.mean(np.sum(part**2, axis=1))) for part in parts]
                marker_rows.append(
                    [forward, left, delay, *scores, *diff[-1], result[2]]
                )
                if delay == 0:
                    curves[(forward, left)] = (obs, pred)
            writer.writerow(["early", forward, left, *result])
            matrix[i, j] = result[2]
    writer.writerow(["late", 0.0, 0.0, *summarize_offsets(replay(before[-1]))])
fig, ax = plt.subplots(figsize=(6, 5))
heat = ax.imshow(matrix, origin="lower", vmin=20, vmax=80, cmap="viridis")
ax.set_xticks(range(len(offsets)), [f"{x:g}" for x in offsets])
ax.set_yticks(range(len(offsets)), [f"{x:g}" for x in offsets])
ax.set_xlabel("Robot start position, left (mm)")
ax.set_ylabel("Robot start position, forward (mm)")
for i in range(len(offsets)):
    for j in range(len(offsets)):
        ax.text(
            j,
            i,
            f"{matrix[i, j]:.0f}",
            ha="center",
            va="center",
            color="white" if matrix[i, j] < 50 else "black",
        )
fig.colorbar(heat, label="Minimum carried cube center height (mm)")
fig.tight_layout()
fig.savefig(out / "pickup-offsets.png", dpi=150)

with (out / "pickup-marker-grid.csv").open("w") as f:
    writer = csv.writer(f, lineterminator="\n")
    writer.writerow(
        [
            "robot_forward_mm",
            "robot_left_mm",
            "assumed_camera_delay_s",
            "early_planar_rmse_mm",
            "late_planar_rmse_mm",
            "last_forward_error_mm",
            "last_left_error_mm",
            "min_carry_z_mm",
        ]
    )
    writer.writerows(marker_rows)
selected = min((r for r in marker_rows if r[2] == 0), key=lambda r: r[3])
fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
obs, _ = curves[(0, 0)]
for k, ax in enumerate(axes):
    ax.scatter(
        sightings[:, 0] - begin,
        obs[:, k],
        label="Physical marker + SDK odometry",
        color="black",
        s=18,
    )
    choices = dict.fromkeys([(0.0, 0.0), (0.0, 4.0), tuple(selected[:2])])
    for forward, left in choices:
        ax.plot(
            sightings[:, 0] - begin,
            curves[(forward, left)][1][:, k],
            label=f"Replay offset (forward {forward:g}, left {left:g}) mm",
        )
    ax.axvline(
        (sightings[split - 1, 0] + sightings[split, 0]) / 2 - begin,
        color="gray",
        linestyle=":",
    )
    ax.set_ylabel(["Cube forward (mm)", "Cube left (mm)"][k])
    ax.legend(fontsize=8)
axes[-1].set_xlabel("Seconds from pickup command · later sightings held out")
fig.tight_layout()
fig.savefig(out / "pickup-marker-fit.png", dpi=150)
