# Test of the 5 mm SDK lift tolerance from measured starting heights

Eight new docked probes tested the existing 5 mm rule without changing its value. Each absolute target was calculated immediately before the command from the physical encoder height. The physical lift stayed still at ±4.5 mm and moved at ±5.5 mm on both repeats in both directions.

| Requested offset | Physical moves | Full replay moves | Physical maximum excursions (mm) |
|---|---:|---:|---|
| −4.5 mm | 0/2 | 0/2 | 0, 0 |
| +4.5 mm | 0/2 | 2/2 | 0, 0 |
| −5.5 mm | 2/2 | 0/2 | 7.25, 7.26 |
| +5.5 mm | 2/2 | 2/2 | 6.17, 5.12 |

![Measured and simulated encoder travel from each starting height](boundary.png)

Applied to the measured starting height, the frozen rule correctly predicted all eight decisions to move or stay still. The full canonical replay took the same absolute targets and reproduced four of eight decisions. Each mismatch had a starting-height error large enough to put the target on the opposite side of the 5 mm boundary. For example, on trial 3 the target was 5.50 mm below the physical encoder but only 3.09 mm below the simulated encoder. The physical encoder traveled 7.25 mm while the simulator held. Matching all eight decisions with measured starting heights validates the entry check within this experiment. It does not validate the trajectory or reproduce how that starting height arose.

Each cycle raised to 64 mm in a requested 0.60 s and lowered to 52 mm in a requested 0.45 s after a 0.50 s pause. The probe used the settled encoder height 0.25 s after the lower returned. The analysis independently verified the offsets against the last recorded pre-probe packet. In a 1.6 s window we measured maximum absolute displacement from that packet; above 0.15 mm was classified as motion. All four detected movements exceeded 5 mm. The in-position flag cleared exactly on the four physical probes with measured travel. SDK command returns all succeeded and all 619 state packets reported dock contact. The robot was left charging with its lift lowered. This single unloaded robot brackets the physical boundary over the tested interval; equality at 5.0 mm was not tested.

[Per-probe scores](boundary.csv) · [SDK capture](sdk.csv) · [Canonical replay](replay.csv) · [Action returns](returns.csv) · [Analysis](analyze.py) · [Original tolerance change](../near-targets/README.md). From this directory run python3 ../reissue/replay.py . followed by python3 analyze.py.
