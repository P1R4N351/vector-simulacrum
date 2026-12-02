"""Unattached Vector 2 cube pickup transfer against overhead-labeled physical runs."""

import csv
import gzip
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from shelf_motor import simulate

out = Path(__file__).resolve().parent
source = out.parents[1] / "unit3-native-pickup"
records = [
    ("events", ["baseline"]),
    ("series-1", ["short pulse"]),
    ("rotation-verified", ["improper grip", "right-first grip"]),
    ("rotation-false-carry", ["false carry"]),
]
fig, axes = plt.subplots(5, 1, figsize=(9, 10))
scores = []
warm_scores = []
warm_fig, warm_axes = plt.subplots(5, 1, figsize=(9, 10), sharey=True)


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
            traj, rest, _, _, _ = simulate(m, ts, data, place, flat=init == "last, flat")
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
        pane = warm_axes[len(warm_scores) // 3]
        mark = sightings[-1]
        for history in ("stationary", "moving", "moving, cleared"):
            traj, z, initial_speed, overlap, offset_mm = simulate(
                mark, ts, data, place, flat=True, history=history
            )
            held = traj[traj[:, 0] >= end, 1]
            measured_speed = np.mean(
                [np.interp(mark["t"], ts, data[:, k]) for k in (6, 7)]
            )
            warm_scores.append(
                [
                    label,
                    history,
                    measured_speed,
                    initial_speed,
                    overlap,
                    offset_mm,
                    z,
                    held.min(),
                    held.max(),
                    int(held.min() > 45),
                    int(physical),
                ]
            )
            pane.plot(traj[:, 0] - start, traj[:, 1], label=history)
        pane.axvspan(end - start, place - start, color="gray", alpha=0.15)
        pane.axhline(45, color="gray", ls=":", lw=0.8)
        pane.set_title(label, fontsize=9)
        pane.set_ylabel("Z (mm)")
        pane.legend(fontsize=7, ncol=2)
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

warm_axes[-1].set_xlabel("Seconds from pickup command · shaded interval is scored")
warm_fig.tight_layout()
warm_fig.savefig(out / "shelf-warm.png", dpi=150)
with (out / "shelf-warm.csv").open("w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        "condition history physical_initial_speed_mmps replay_initial_speed_mmps initial_robot_cube_overlap_mm forward_offset_mm initial_cube_z_mm min_carry_z_mm max_carry_z_mm sim_carry visual_carry".split()
    )
    w.writerows(warm_scores)
