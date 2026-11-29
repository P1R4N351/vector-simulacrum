# Where the docked lower diverges

The physical encoder reached 58 mm earlier than the frozen replay on all eight lowers. Starting height accounted for some of the gap. Measured from each trace’s own pre-command height, the robot still completed the first 6 mm earlier on seven lowers and in the same SDK sample on the eighth.

![Eight physical and simulated lower trajectories, each ending at its own first ready packet](pace-replay.png)

| Requested lower | Median time to 58 mm, physical / sim | Sampled at or below 52 mm by ready, physical / sim | Median ready time, physical / sim |
|---|---:|---:|---:|
| 0.45 s | 0.306 / 0.396 s | 2/4 / 4/4 | 0.908 / 0.729 s |
| 0.75 s | 0.400 / 0.570 s | 3/4 / 4/4 | 1.357 / 0.997 s |

Three physical moves reported ready while the entire sampled path remained above 52 mm. Their minima were 53.02–53.70 mm. The other five crossed 52 mm and reported ready between 1.178 and 1.481 s, later than each matched replay. The simulator undershot on all eight moves and recovered zero measured height between minimum and ready. Shifting the whole simulated trace later would worsen its already-late midpoint. A controller model has to account for both the early descent and the variable terminal approach.

Reproduction uses the full recorded command sequence, actual requested durations, canonical docked MuJoCo model and physical SDK receipt times. Milestones are first qualifying packets, with no sub-packet interpolation. Minima and crossings are evaluated from the first cleared in-position flag through its first return. The initial reference for a 6 mm drop is the last pre-command packet. This run has encoder evidence only, four repeats per duration and one unloaded unit. There was no parameter fit.

[Physical recording](README.md) · [Per-move milestones](milestones.csv) · [Simulation packets](replay.csv) · [Simulation action results](returns.csv) · [Replay](replay.py) · [Analysis](milestones.py)
