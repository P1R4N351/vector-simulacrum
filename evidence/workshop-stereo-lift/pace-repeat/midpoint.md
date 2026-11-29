# Does speed halfway down predict whether the fork crosses 52 mm?

The fastest held-out descent at the midpoint (101.85 mm/s) stopped above target, at 53.02 mm. A descent at 50.23 mm/s continued to 50.26 mm. A speed threshold learned on earlier lowers missed all three held-out stops above target.

![Midpoint speed versus minimum height, with calibration and held-out runs shown separately](midpoint.png)

We used three earlier sessions of unloaded 64→52 mm moves on the same docked robot, all at a requested 0.60 s. At the first SDK sample at or below 58 mm we estimated downward speed from the encoder difference over the preceding two packet intervals. Every feature window ended above the 52 mm target. The outcome was whether any subsequent sample reached or passed 52 mm through the first returning in-position flag. Times are host receipt times.

The candidate predicts crossing above a speed threshold. Earlier moves selected 54.96 mm/s by maximizing balanced accuracy (mean of sensitivity and specificity). The eight later moves at 0.45 and 0.75 s were scored once at this frozen threshold.

| Sample | Crossings identified | Stops above target identified | Balanced accuracy |
|---|---:|---:|---:|
| Earlier | 22 / 26 | 1 / 2 | 0.67 |
| Held out | 4 / 5 | 0 / 3 | 0.40 |

Always predicting a crossing would score 5/8 correct on the held-out sample, versus 4/8 for the speed rule. Only two earlier examples stopped above target, limiting calibration, and commanded durations changed between sessions. Midpoint speed alone does not justify switching the simulated controller into an overshoot mode. The endpoint differences leave room for later motor commands, friction and measurement effects. This comparison does not distinguish those mechanisms.

[All per-trial inputs and predictions](midpoint.csv) · [Analysis](midpoint.py) · [Physical and simulated trajectories](milestones.md)
