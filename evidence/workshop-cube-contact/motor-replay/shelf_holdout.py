"""Unattached Vector 2 cube pickup transfer against overhead-labeled physical runs."""

import csv
import gzip
import json
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np

from encoder_replay import EncoderReplay
from simulacrum import mjcf, params
from simulacrum.robot import CONTROL_OVERRIDE

out = Path(__file__).resolve().parent
source = out.parents[1] / "unit3-native-pickup"
v = params.values(params.load(model="vector_2"))
records = [
    ("events", ["baseline"]),
    ("series-1", ["short pulse"]),
    ("rotation-verified", ["improper grip", "right-first grip"]),
    ("rotation-false-carry", ["false carry"]),
]
fig, axes = plt.subplots(5, 1, figsize=(9, 10))
scores = []


def simulate(marker, t, data, until, flat=False):
    start = marker["t"]
    p = marker["data"]["pose"]

    def sample(at):
        return [np.interp(at, t, col) for col in data.T]

    x, y, z, yaw, h, head, *_ = sample(start)
    sim = EncoderReplay(
        v,
        control_level=CONTROL_OVERRIDE,
        heading_deg=np.degrees(yaw),
        head_deg=np.degrees(head),
        lift_mm=h,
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
    cube.qvel[:] = 0
    mujoco.mj_forward(sim.model, sim.data)
    sim.advance(0.25)
    settled = cube.qpos[2] * 1000
    result = []
    for tick in range(int((until - start) / sim.dt)):
        at = start + tick * sim.dt
        _, _, _, _, h, head, l, r = sample(at)
        sim.command = l, r, head, mjcf.lift_angle_of_height(v, h)
        s = sim.step()
        result.append([at + sim.dt, cube.qpos[2] * 1000, s.lift_height_mm])
    return np.array(result), settled


for name, labels in records:
    with gzip.open(source / (name + ".jsonl.gz"), "rt") as f:
        events = list(map(json.loads, f))

    def actions(kind, action):
        return [
            e["t"] for e in events if e["kind"] == kind and e.get("action") == action
        ]

    for label, start, end in zip(
        labels, actions("begin", "pickup"), actions("end", "pickup"), strict=True
    ):
        place = min(t for t in actions("begin", "place") if t > end)
        states = [
            e
            for e in events
            if e.get("name") == "robot_state" and start - 2 <= e["t"] <= place + 1
        ]
        origin = {e["data"]["pose"].get("origin_id", 0) for e in states}
        assert len(origin) == 1
        ts = np.array([e["t"] for e in states])
        data = []
        for e in states:
            d = e["data"]
            data.append(
                [
                    *[d["pose"].get(k, 0) for k in ("x", "y", "z")],
                    *[
                        d.get(k, 0)
                        for k in (
                            "pose_angle_rad",
                            "lift_height_mm",
                            "head_angle_rad",
                            "left_wheel_speed_mmps",
                            "right_wheel_speed_mmps",
                        )
                    ],
                ]
            )
        data = np.array(data)
        low = ts[(ts >= start) & (ts < end) & (data[:, 4] < 40)].max()
        sightings = [
            e
            for e in events
            if e.get("name") == "robot_observed_object"
            and start - 1 <= e["t"] <= low
            and e["data"].get("object_type") == "BLOCK_LIGHTCUBE1"
            and e["data"]["pose"].get("origin_id", 0) in origin
        ]
        ax = axes[len(scores) // 3]
        for init, m in [
            ("first", sightings[0]),
            ("last", sightings[-1]),
            ("last, flat", sightings[-1]),
        ]:
            traj, rest = simulate(m, ts, data, place, flat=init == "last, flat")
            held = traj[traj[:, 0] >= end]
            physical = label != "false carry"
            min_height = held[:, 1].min()
            sustained = min_height > 45
            scores.append(
                [
                    label,
                    init,
                    m["t"] - start,
                    low - m["t"],
                    rest,
                    held[:, 1].max(),
                    min_height,
                    int(sustained),
                    int(physical),
                ]
            )
            ax.plot(traj[:, 0] - start, traj[:, 1], label=init + " sighting")
        ax.axvspan(end - start, place - start, color="gray", alpha=0.15)
        ax.axhline(45, color="gray", ls=":", lw=0.8)
        ax.set_title(
            f"{label} · overhead: {'carried' if physical else 'on shelf'}", fontsize=9
        )
        ax.legend(fontsize=7, ncol=2)
        ax.set_ylabel("Z (mm)")
axes[-1].set_xlabel("Seconds from pickup command · shading is scored interval")
fig.tight_layout()
fig.savefig(out / "shelf-holdout.png", dpi=150)
with (out / "shelf-holdout.csv").open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        "condition initialization marker_rel_s seconds_before_last_low_lift settled_z_mm post_action_max_z_mm post_action_min_z_mm sim_carry visual_carry".split()
    )
    w.writerows(scores)
