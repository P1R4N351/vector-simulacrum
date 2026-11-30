# Does the current web cube change printed-fork support?

The fork replay's archived collision fixture differs from the current canonical Vector 2 scene. The fixture uses 62 boxes and spans 44.30 mm across rubber pads. The web cube uses 103 boxes and spans 45.31 mm. The mass is 50 g in both. The diagonal moments are 1.6133e−5 and 1.6875e−5 kg·m², respectively. The current shell also explicitly specifies a 4 ms contact time constant. At mid-height, 17 mm off the centerline on the positive-Y side, the front shell surface sits at x=12.08 mm in the fixture and x=12.53 mm in the web cube.

![Front shell cross-section at cube mid-height](cube-recess.png)

We repeated the same 192 left/right insertions with the printed fork and links. The shape-only test imports the current box positions and sizes while preserving the fixture inertia and material settings. The current-cube test imports the web cube's geometry, contact settings and inertia. Both preserve the fixture collision masks so the cube still interacts with the printed fork, links and shelf. This is a cube substitution in the fork replay, with a fixed robot pose and a guided insertion.

| Cube | Step | Longest time until shelf | Median mean upward force, same starting trials |
|---|---:|---:|---:|
| Archived | 1 ms | 154 ms | 5.78% of cube weight |
| Current shape only | 1 ms | 154 ms | 5.56% |
| Current cube | 1 ms | 154 ms | 5.91% |
| Archived | 0.5 ms | 153 ms | 5.30% |
| Current cube | 0.5 ms | 153 ms | 4.74% |

The support column keeps the 32 inputs selected on the archived cube at each step, before examining their current-cube outcomes. Individual first-contact times moved by up to 25.5 ms on the current cube. All current-cube trials still hit the shelf before the recorded 350 ms hold. Selecting on the current cube's own final pose instead gives 37 fork-contact trials within 5° at 1 ms and 36 at 0.5 ms, with median mean support of 5.25% and 5.39%. The geometry revision matters for individual contacts, but importing it does not recover the physical grip. The current web body is the appropriate reference for further geometry tests; the archived cube is retained as a reproducible control.

![Time to shelf and same-input support comparison](cube-revision.png)

Run lateral_seat.py with the [printed fixture](coupled-hold.md) and --loads, using --cube shape at 1 ms and --cube current at both steps. Run cube_revision.py with the same fixture path to regenerate both plots. [Current cube, 1 ms](lateral-current-1ms.csv) · [0.5 ms](lateral-current-0.5ms.csv) · [Shape-only](lateral-shape-1ms.csv).
