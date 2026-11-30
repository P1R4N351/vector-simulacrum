"""Compare free-cube motion from two pre-approach starts with overhead timing."""

import csv
import gzip
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from shelf_motor import simulate

out = Path(__file__).resolve().parent
source = out.parents[1] / "unit3-native-pickup"
with (out / "shelf-frames.csv").open() as stream:
    frames = list(csv.DictReader(stream))
fig, axes = plt.subplots(2, 2, figsize=(10, 6), sharex=True)
rows = []
for column, (label, log) in enumerate(
    [("baseline", "events"), ("false carry", "rotation-false-carry")]
):
    with gzip.open(source / (log + ".jsonl.gz"), "rt") as stream:
        events = list(map(json.loads, stream))

    def action(kind, which):
        return min(
            e["t"] for e in events if e["kind"] == kind and e.get("action") == which
        )

    start, end, place = (
        action("begin", "pickup"),
        action("end", "pickup"),
        action("begin", "place"),
    )
    states = [
        e
        for e in events
        if e.get("name") == "robot_state" and start - 2 <= e["t"] <= place + 1
    ]
    (origin,) = {e["data"]["pose"].get("origin_id", 0) for e in states}
    ts = np.array([e["t"] for e in states])
    data = np.array(
        [
            [
                *[e["data"]["pose"].get(k, 0) for k in ("x", "y", "z")],
                *[
                    e["data"].get(k, 0)
                    for k in (
                        "pose_angle_rad",
                        "lift_height_mm",
                        "head_angle_rad",
                        "left_wheel_speed_mmps",
                        "right_wheel_speed_mmps",
                    )
                ],
            ]
            for e in states
        ]
    )
    photos = {float(r["overhead_host_s"]): r for r in frames if r["condition"] == label}
    observed = np.array(sorted(photos))
    final = float(photos[observed[0]]["marker_host_s"])
    xy = np.array(
        [
            [float(photos[t][key]) for key in ("glyph_x_px", "glyph_y_px")]
            for t in observed
        ]
    )
    pixels = np.linalg.norm(xy - xy[0], axis=1)
    axes[0, column].plot(
        observed - final, pixels, "o:", color="black", label="overhead samples"
    )
    axes[0, column].set_title(label)
    axes[0, column].set_ylabel("Glyph displacement (px)")
    marks = [
        e
        for e in events
        if e.get("name") == "robot_observed_object"
        and e["data"].get("object_type") == "BLOCK_LIGHTCUBE1"
        and e["data"]["pose"].get("origin_id", 0) == origin
        and start - 1 <= e["t"] <= observed[0] - 0.5
    ]
    for kind, mark in [("first", marks[0]), ("recent", marks[-1])]:
        assert ts[0] <= mark["t"] - 1 and ts[-1] >= place
        traj, _, _, overlap, _ = simulate(
            mark, ts, data, place, flat=True, history="moving"
        )
        t = traj[:, 0]
        delta = traj[:, 3:5]
        distance = np.linalg.norm(delta, axis=1)
        first = np.flatnonzero(distance >= 1)
        onset = t[first[0]] - final if len(first) else None
        origin_xy = [np.interp(observed[0], t, d) for d in delta.T]
        aligned = np.linalg.norm(delta - origin_xy, axis=1)
        visible = (t - final >= -0.7) & (t - final <= 0.65)
        axes[1, column].plot((t - final)[visible], aligned[visible], label=kind)
        for when, px in zip(observed, pixels, strict=True):
            rows.append(
                [
                    label,
                    kind,
                    mark["t"] - final,
                    overlap,
                    onset,
                    when - final,
                    px,
                    np.interp(when, t, aligned),
                    int(traj[t >= end, 1].min() > 45),
                ]
            )
    axes[1, column].set_ylabel("Cube XY displacement (mm)")
    axes[1, column].set_xlabel("Seconds from final SDK cube observation")
    for pane in axes[:, column]:
        pane.axvline(0, color="gray", lw=0.7)
        pane.legend()
        pane.set_xlim(-0.7, 0.65)
    axes[1, column].set_ylim(bottom=0)
fig.tight_layout()
fig.savefig(out / "shelf-approach.png", dpi=150)
with (out / "shelf-approach.csv").open("w") as stream:
    w = csv.writer(stream, lineterminator="\n")
    w.writerow(
        "trial start marker_rel_s initial_overlap_mm first_1mm_rel_s overhead_rel_s glyph_from_first_px sim_from_first_overhead_mm sim_carry".split()
    )
    w.writerows(rows)
