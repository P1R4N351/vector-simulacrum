# Do the visually plausible releases reproduce the impact?

Neither positive Y spin that matched the set-down marker angles improved on zero initial spin at the baseline packet phase in either recording. At the recorded pickup peak the accelerometer read **(−1.61, +2.02, +3.08) g**. At the corresponding sample the +2 rad/s Y replay gave **(+0.57, −0.05, +0.65) g**. It misses the sign of X as well as the strength of the impact.

| Initial rotation | Pickup XYZ RMS at 5 ms | Shelf XYZ RMS at 15 ms |
|---|---:|---:|
| Zero | 1.344 g | 1.568 g |
| −4 rad/s X | 1.848 g | 1.849 g |
| +2 rad/s Y | 1.357 g | 2.136 g |
| +4 rad/s Y | 1.483 g | 1.614 g |

![Recorded and simulated acceleration over five consecutive slots](force.png)

For each recording the phase is selected on the zero-spin replay and then held fixed across all four conditions. Each RMS covers the three signed axes over the three slots following the two recorded low-force samples. Across all six tested phases, neither positive Y spin produces the required low-force pair at the **same** phase on both recordings. The devices need not release at the same sampling phase. Even allowing the most favorable phase separately, pickup errors for +2 and +4 Y are 1.357 and 1.455 g, and shelf errors are 1.585 and 1.614 g. This is a cross-check on previously published recordings, not prospective validation.

The camera offsets also carry a timing implication. For +2 Y, if visible separation in frame 352 is 135 ms after terminal release as in the angular match, the low-force packet arrives 145–155 ms after the simulated packet would have been produced. For +4 Y at the nominal 100 ms offset, the corresponding interval is 110–120 ms. These are conditional residuals between clocks and events, not measured radio latencies. The recorded 285 ms gap and subsequent packet bunching prevent using receipt time alone to reject either interval.

The simulated cube's release orientation, 3 mm clearance, −150 mm/s horizontal speed, centered sensor and contact model are fixed here. Matching visible rocking alone does not recover the signed impact under those assumptions. In particular, the optically compatible spins give positive X at the recorded pickup peak for every phase that reproduces the low pair. The data do not single out friction as the cause.

[All phases and peak vectors](force.csv) · [Reproduction script](force.py) · [Two-face registration](two-face.md) · [Canonical packet exports](../../../shelf-roll-stop/release-pitch/README.md)
