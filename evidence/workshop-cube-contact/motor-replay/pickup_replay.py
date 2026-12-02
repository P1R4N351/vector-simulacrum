"""Independent transfer check from marker reacquisition through pickup and placement."""

import csv
from pathlib import Path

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


def replay(
    marker, forward_mm=0.0, left_mm=0.0, wheel_inputs=None, clear=False, end=None
):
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
        cube=None if clear else "free",
        obstacles=obstacles,
    )
    if not clear:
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
    for idx, t in enumerate(np.arange(start, (end or placed) - sim.dt, sim.dt)):
        height, l, r, _, _, _, head = sample(t)
        if wheel_inputs is not None and idx < len(wheel_inputs):
            l, r = wheel_inputs[idx]
        sim.command = (l, r, head, mjcf.lift_angle_of_height(v, height))
        s = sim.step()
        wheels = [s.left_wheel_speed_mmps, s.right_wheel_speed_mmps]
        if clear:
            result.append([t + sim.dt, *wheels])
            continue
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
                *wheels,
            ]
        )
    return np.array(result)
