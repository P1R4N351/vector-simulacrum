# The simulated negative-X impact comes late, or is absent

During the recorded pickup set-down, cube X reached **−1.61 g** at the third sample after the low-force pair. By sample six its signed sum was **−3.40 g·slots**. At sample twelve it was still **−3.31 g·slots**. The +2 rad/s Y replay never went negative over those twelve samples at any phase that preserved the observed low pair. The +4 rad/s Y replay did produce a negative spike at two phases, but it hit the simulated −4 g limit at sample **11** (5 ms phase) or **10** (25 ms phase). The earlier simulated X sample corresponding to the measured peak was positive in both.

![Recorded and simulated cube X and running sum for two events](pulse.png)

| Twelve samples after the low pair | Recorded X sum | Zero spin | +2 rad/s Y | +4 rad/s Y |
|---|---:|---:|---:|---:|
| Pickup, fixed 5 ms phase | −3.31 | +6.97 | +6.23 | +0.45 |
| Shelf, fixed 15 ms phase | +2.30 | +0.51 | +1.23 | +2.45 |

The sums are in g·slots. The shelf +4 Y total is close, but earlier [sample-by-sample scoring](force.md) shows it still has higher three-axis RMS error than zero spin. Pickup +4 Y at 25 ms is the only tested eligible run with a negative twelve-slot total (−0.82). Its clipped late spike and positive first nine samples differ from the early negative pulse on hardware. The direction error therefore depends on the replay: +2 Y misses the negative excursion, while +4 Y can produce one at the wrong point in the sequence and with excessive amplitude.

We align to the two low-magnitude slots using the recorded packet slot index and accumulate the following 3, 6, 9 and 12 samples. The figure uses the fixed baseline phases from the [earlier comparison](force.md); the CSV retains every phase with the required low pair. We also sum the amount by which X falls below −1 g per slot. The physical pickup result is 0.88 g·slots versus 0 for +2 Y and 3.00 for +4 Y at 5 ms. This metric isolates the portion beyond any static gravity projection. The signed sums include gravity in a rotating sensor frame and cannot be read as chassis-frame momentum or cube velocity change. BLE delivery intervals do not set the sample spacing in this comparison.

[All axes and windows](pulse.csv) · [Reproduction script](pulse.py) · [Previous same-view camera comparison](two-face.md)
