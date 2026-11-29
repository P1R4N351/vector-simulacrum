## Accelerometer scatter at opposite headings

Reanalyzed the shelf head sweep using only stationary windows at A and B. Each visit contains approximately 1.3 seconds of SDK reports. Excluded setup and transit, required both wheel speeds to be zero and gyro magnitude below 0.05 rad/s, and collapsed consecutively identical X/Z pairs. The 54 holds contribute 1,219 samples. This is a reanalysis of physical recordings collected off the dock.

At spot A, median within-hold X scatter was 1.90 and 2.06 mg at the 0° heading, versus 3.92 and 4.00 mg at 180° for the two arrival directions. At B the corresponding ranges were 1.30–2.10 mg and 1.78–1.94 mg. All sweeps used the same head targets. The separate A 90° sweep also reached 4.03 mg. The increase at A repeated after both directions of approach. The recording order and headings were not randomized, so these data cannot identify a shelf or chassis cause.

A physical prediction for small pitch fluctuations is a change of specific force perpendicular to the mean gravity vector in the head X–Z plane. Compare constant sensor-frame covariance with constant covariance plus a nonnegative variance along that perpendicular. Fit both at B, weighting each hold equally and requiring the residual covariance to be positive semidefinite. Mean gravity direction for each held-out window supplies the orientation. Its within-window covariance is withheld from fitting. The pitch term of 0.887 mg² corresponds to about 0.054 degrees RMS if all of it represents angular motion.

| Held-out A headings | Fixed covariance RMSE (mg²) | With pitch term (mg²) |
|---|---:|---:|
| 0° and 180° | 4.92 | 4.87 |
| 90° | 6.74 | 6.68 |

The roughly 1% improvement leaves the large sweep-to-sweep change unexplained. The short windows also limit the precision of individual variance and lag-one estimates. The simulator retains its existing accelerometer noise model.

[Within-hold scatter by sweep](noise-by-sweep.png) · [Covariance overlay](noise-orientation.png) · [Scores](noise-orientation.csv) · [Sweep statistics](noise-by-sweep.csv). Run python noise-orientation.py alongside samples.csv to reproduce both figures.
