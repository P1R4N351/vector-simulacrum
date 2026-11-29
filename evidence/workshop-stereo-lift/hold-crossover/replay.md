# Canonical replay of the 16 physical hold-crossover cycles

The workshop model reproduced first in-position timing within 5% on **13 of 16 raises** and **3 of 16 lowers**. It reported the lower ready **312 ms early on average** and produced zero encoder rebound on all 16. The hardware encoder showed twelve rebounds, eight corroborated by both stereo views after correcting frame delivery time.

| Metric | Raise to 64 mm | Lower to 52 mm |
|---|---:|---:|
| First in-position mean absolute error | 12 ms | 312 ms |
| Median per-move trajectory RMSE through physical action return | 1.38 mm | 1.83 mm |
| Simulated first in-position range | 0.807–0.903 s | 0.801–0.925 s |

![Measured and simulated height trajectories, lower readiness and rebound](hold-replay.png)

**The discrepancy starts before settling.** On the eight stereo-confirmed lowers the simulator first crossed 54 mm an average 145 ms early. From that crossing to in-position it spent another 199 ms versus 474 ms on the robot. These two contributions total a 420 ms mean early finish. Across the four physical lowers with zero encoder rebound, the mean finish bias was only 16 ms early. A blanket completion delay applied to every lower would penalize those moves and would still leave the fork path wrong.

The frozen baseline uses the existing docked workshop MuJoCo WASM runner, initial recorded head and lift positions, actual command intervals and all 950 SDK state receipt times. All 32 simulated actions completed. A 2 mm approach threshold is a descriptive landmark, scored at the first observed sample (54 mm descending, 62 mm ascending). A move first reports in position when its flag returns after clearing. The rebound amplitude uses the minimum recorded height through that flag. Differences near one sample should be interpreted with the SDK cadence in mind.

[Trial scores](hold-replay-scores.csv) · [Simulated states](replay.csv) · [Action returns](returns.csv) · [Physical recording](README.md) · [Stereo time correction](clock.md)

Run python hold_replay.py with the canonical web dependencies installed, then python score_replay.py with NumPy and Matplotlib.
