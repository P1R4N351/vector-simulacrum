# Can the accelerometer location recover the cube’s impact?

**Moving the sensor improves the shelf fit and slightly worsens the held-out pickup impact.** The shelf-selected site was (+15, +15, −15) mm relative to the center in cube coordinates. An earlier wheelstand recording [independently selected the same corner](../../reproduction/impact-location.md). The physical chip location is still unknown.

| Recording | Center sensor | Shelf-selected sensor | Scored phase |
|---|---:|---:|---:|
| Shelf release, first three impact samples | 1.615 g RMS error | 1.461 g | 10 ms |
| Pickup, first three impact samples | 1.297 g | 1.317 g | 0 ms |
| Shelf, following five samples | 0.619 g | 0.586 g | 10 ms |
| Pickup, following five samples | 0.937 g | 0.915 g | 0 ms |

Freezing both site and shelf phase missed the physical low-force pair on pickup. Allowing pickup its best qualifying phase gave the 0 ms comparison above for both sites. Of 162 site/phase cases for each recording, 54 reproduced the physical low-force pair.

**The missing peak has a timing component.** At sample five on the pickup the physical vertical channel read +3.079 g. Qualifying simulations ranged from +0.481 to +1.513 g there. The largest simulated positive Z reading anywhere in the 200 ms pickup sweep was +3.392 g, across all sites and phases. The simulated sensor can report that amplitude under these conditions. The observed sequence remains unexplained. Even allowing any retained slot and dropping the low-force requirement, the closest simultaneous XYZ vector to the physical peak remained **2.51 g away on the shelf and 3.33 g away on pickup** (Euclidean distance). The pickup minimum came from a near-rest slot. This lower bound covers the discrete sites, phases and samples in this sweep. A simple time shift of those traces cannot recover the three-axis peak. [Nearest simulated vectors](nearest-peak.csv)

The canonical sensor stays at the center.

![Measured and simulated cube release accelerations](locations.png)

## Replay and controls

The shelf camera constrains the net travel for one release. Its [previously selected replay](../release-pitch/README.md) uses 3 mm of clearance at the lowest corner, a world-X speed of −150 mm/s and a cube-X roll rate of −3 rad/s. The pickup uses its own recorded starting gravity direction. Both replays use those same release settings, the production cube sensor filter and the original six acquisition phases spaced 5 ms apart. Absolute yaw, fork contact during the real release and the physical chip coordinates remain uncertain.

We placed a simulated accelerometer at each combination of −15, 0 and +15 mm along the three body axes. These 27 locations sample the previously documented sensitivity range. The grid includes hypothetical locations within the battery volume. Moving the sensor did not change the simulated cube's horizontal travel to within 1e−9 mm at each phase. Both center streams reproduced the archived packets from the prior canonical release replay exactly.

A candidate qualifies when the two physical low-force slots fall below 0.05 g in the same packet positions in the simulation. The fit minimizes RMS error over the following three XYZ samples (nine signed components). The next five XYZ samples are scored separately and excluded from fitting. The gray band shows the range over qualifying cases; different sites and phases may define each boundary. Phase is unknown on the hardware, and phase selection using pickup data makes the corresponding error optimistic.

[Scores for all 324 cases](scores.csv) · [Simulated packets](packets.csv.gz) · [Travel controls](travel.csv) · [Shelf recording](../S22B/cube.csv.gz) · [Pickup recording](../../R5/cube.csv.gz)

From this directory, run `python3 sweep.py` with the web dependencies installed, then `python3 score.py` with NumPy and Matplotlib. The scoring step can also use the archived packets and travel controls directly.

The [rubber corner comparison](compliance/README.md) tests the same two releases at three contact time constants with the sensor at the canonical center.

The [1 ms release phase sweep](fine-phase/README.md) checks all 30 phases and separates the attainable peak magnitude from the fit to signed XYZ.

A [solver timestep sweep](timestep/README.md) tests whether finer integration of the same two landings recovers the transmitted peaks.
