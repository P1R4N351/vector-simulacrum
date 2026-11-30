"""Independent transfer check from marker reacquisition through pickup and placement."""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np

from encoder_replay import EncoderReplay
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


def replay(marker):
    start, *xyzquat = marker
    height, _, _, x0, y0, yaw, head = sample(start)
    sim = EncoderReplay(
        v,
        control_level=CONTROL_OVERRIDE,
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
    for t in np.arange(start, placed - sim.dt, sim.dt):
        height, l, r, _, _, _, head = sample(t)
        sim.command = (l, r, head, mjcf.lift_angle_of_height(v, height))
        s = sim.step()
        result.append(
            [
                t + sim.dt,
                s.lift_height_mm,
                s.x_mm + x0,
                s.y_mm + y0,
                cube.qpos[0] * 1000 + x0,
                cube.qpos[1] * 1000 + y0,
                cube.qpos[2] * 1000,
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
