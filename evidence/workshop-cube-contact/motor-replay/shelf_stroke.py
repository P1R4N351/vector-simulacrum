"""Measure lift tracking in shelf pickups and transfer a single baseline replay lead."""

import csv
import numpy as np

from shelf_motor import simulate


def crossing(t, heights, threshold, after, end):
    ix = np.flatnonzero(
        (t[1:] >= after)
        & (t[1:] <= end)
        & (heights[:-1] < threshold)
        & (heights[1:] >= threshold)
    )
    if not ix.size:
        raise ValueError(f"Missing {threshold} mm crossing after {after}")
    i = ix[0]
    return t[i] + (t[i + 1] - t[i]) * (threshold - heights[i]) / (
        heights[i + 1] - heights[i]
    )


def stroke_trial(label, marker, ts, data, final, end, place, lead, rows, axes):
    recorded = data[:, 4]
    # Last low sample before native pickup completes identifies the final upward stroke.
    low = ts[(ts >= final) & (ts < end) & (recorded < 40)][-1]
    thresholds = [50, 60, 70]
    hits = np.array([crossing(ts, recorded, h, low, end) for h in thresholds])
    center = hits[1]
    near = (ts >= center - 0.4) & (ts <= center + 0.7)
    axes[0].plot(ts[near] - center, recorded[near], "k.-", label="recorded SDK")
    for corrected in (False, True):
        advance = lead if corrected else 0.0
        trace, *_ = simulate(
            marker, ts, data, place, flat=True, history="moving", lift_lead_s=advance
        )
        t, z, lift = trace[:, :3].T
        model_hits = np.array(
            [crossing(t, lift, h, low - 0.25, end + 0.5) for h in thresholds]
        )
        lag = model_hits - hits
        if lead is None:
            lead = max(0.0, float(np.median(lag)))
        keep = (t >= center - 0.4) & (t <= center + 0.7)
        err = np.interp(ts[near], t, lift) - recorded[near]
        support = z[t >= end].min()
        phase = (t >= low - 0.25) & (t <= end)
        peak = z[phase].max()
        name = "advanced" if corrected else "original"
        for ax, values in zip(axes, (lift, z)):
            ax.plot(t[keep] - center, values[keep], label=name)
        rows.append(
            [
                label,
                name,
                advance * 1000,
                *list(lag * 1000),
                len(err),
                np.sqrt(np.mean(err**2)),
                peak,
                support,
                int(support > 45),
                int(label != "false carry"),
            ]
        )
    axes[0].set_ylabel(f"{label}\nLift (mm)")
    axes[1].set_ylabel("Cube center Z (mm)")
    return lead


def save_strokes(out, prefix, rows, fig):
    for ax in fig.axes[-2:]:
        ax.set_xlabel("Seconds from recorded lift crossing 60 mm")
    for ax in fig.axes[:2]:
        ax.legend(fontsize=8)
    fig.savefig(out / f"{prefix}-stroke.png", dpi=150)
    with (out / f"{prefix}-stroke.csv").open("w") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(
            "trial replay lead_ms lag50_ms lag60_ms lag70_ms physical_samples lift_rmse_mm peak_cube_during_stroke_mm min_cube_after_pickup_mm sim_carry filmed_carry".split()
        )
        writer.writerows(rows)
