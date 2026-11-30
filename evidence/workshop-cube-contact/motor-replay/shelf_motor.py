"""Free-cube motor replay shared by the shelf comparisons."""

import mujoco
import numpy as np
from encoder_replay import EncoderReplay
from simulacrum import mjcf, params
from simulacrum.robot import CONTROL_OVERRIDE

v = params.values(params.load(model="vector_2"))


def robot_cube_overlap_mm(sim):
    overlap = 0.0
    for contact in sim.data.contact:
        names = (sim.model.geom(contact.geom1).name, sim.model.geom(contact.geom2).name)
        if sum(n.startswith("cube_") for n in names) == 1 and not {
            "floor",
            "table",
        }.intersection(names):
            overlap = max(overlap, -1000 * contact.dist)
    return overlap


def simulate(
    marker, t, data, until, flat=False, history=None, observer=None, lift_lead_s=0.0
):
    start = marker["t"]
    p = marker["data"]["pose"]

    def sample(at):
        return [np.interp(at, t, col) for col in data.T]

    x, y, z, yaw, h, head, *_ = sample(start)
    pre = start - 1.0 if history in ("moving", "moving, cleared") else start
    _, _, _, init_yaw, init_lift, init_head, *_ = sample(pre)
    sim = EncoderReplay(
        v,
        control_level=CONTROL_OVERRIDE,
        heading_deg=np.degrees(init_yaw),
        head_deg=np.degrees(init_head),
        lift_mm=init_lift,
        cube="free",
    )
    cube = sim.data.joint("cube_root")
    cube.qpos[:] = [
        (p["x"] - x) / 1000,
        (p["y"] - y) / 1000,
        (p.get("z", 0) - z) / 1000,
        *[p.get("q" + str(i), 0) for i in range(4)],
    ]
    if flat:
        # Rotate the nearest upward face normal onto +Z, preserving the visible
        # face identity and applying the minimum world-frame rotation.
        rot = np.zeros(9)
        q = cube.qpos[3:].copy()
        q /= np.linalg.norm(q)
        mujoco.mju_quat2Mat(rot, q)
        rot = rot.reshape(3, 3)
        k = np.argmax(abs(rot[2]))
        normal = np.sign(rot[2, k]) * rot[:, k]
        correction = np.r_[1 + normal[2], np.cross(normal, [0.0, 0.0, 1.0])]
        correction /= np.linalg.norm(correction)
        dest = np.zeros(4)
        mujoco.mju_mulQuat(dest, correction, q)
        cube.qpos[3:] = dest
        cube.qpos[2] = v["cube_size_mm"] / 2000
    if history:
        # Let the cube settle away from the robot while conditioning its motors.
        # At the sighting, register the isolated cube to the observed robot frame.
        marker_xy = cube.qpos[:2].copy()
        cube.qpos[:2] = [-0.18, 0.16]
        mujoco.mj_forward(sim.model, sim.data)
        sim.advance(0.25)
        for tick in range(round(1.0 / sim.dt)):
            if history in ("moving", "moving, cleared"):
                _, _, _, _, lh, ha, l, r = sample(pre + tick * sim.dt)
                if lift_lead_s:
                    lh = np.interp(pre + tick * sim.dt + lift_lead_s, t, data[:, 4])
                sim.command = l, r, ha, mjcf.lift_angle_of_height(v, lh)
            sim.step()
        theta = sim._yaw() - yaw
        cs, sn = np.cos(theta), np.sin(theta)
        cube.qpos[:2] = sim.data.qpos[:2] + np.array([[cs, -sn], [sn, cs]]) @ marker_xy
        aligned = np.zeros(4)
        mujoco.mju_mulQuat(
            aligned,
            np.array([np.cos(theta / 2), 0, 0, np.sin(theta / 2)]),
            cube.qpos[3:].copy(),
        )
        cube.qpos[3:] = aligned
    cube.qvel[:] = 0
    mujoco.mj_forward(sim.model, sim.data)
    if not history:
        sim.advance(0.25)
    initial_speed = (
        sim.state.left_wheel_speed_mmps + sim.state.right_wheel_speed_mmps
    ) / 2
    overlap = robot_cube_overlap_mm(sim)
    offset_mm = 0.0
    if history == "moving, cleared":
        direction = np.array([np.cos(sim._yaw()), np.sin(sim._yaw())])
        # First nonpenetrating placement on a 0.1 mm forward grid.
        while overlap > 0 and offset_mm < 20:
            cube.qpos[:2] += direction * 0.0001
            offset_mm = round(offset_mm + 0.1, 1)
            mujoco.mj_forward(sim.model, sim.data)
            overlap = robot_cube_overlap_mm(sim)
        if overlap > 0:
            raise ValueError("Could not clear initial cube overlap within 20 mm")
    settled = cube.qpos[2] * 1000
    result = []
    reference_xy = cube.qpos[:2].copy()
    for tick in range(int((until - start) / sim.dt)):
        at = start + tick * sim.dt
        _, _, _, _, h, head, l, r = sample(at)
        if lift_lead_s:
            h = np.interp(at + lift_lead_s, t, data[:, 4])
        sim.command = l, r, head, mjcf.lift_angle_of_height(v, h)
        s = sim.step()
        if observer is not None:
            observer(sim, at + sim.dt)
        result.append(
            [
                at + sim.dt,
                cube.qpos[2] * 1000,
                s.lift_height_mm,
                *((cube.qpos[:2] - reference_xy) * 1000),
            ]
        )
    return np.array(result), settled, initial_speed, overlap, offset_mm
