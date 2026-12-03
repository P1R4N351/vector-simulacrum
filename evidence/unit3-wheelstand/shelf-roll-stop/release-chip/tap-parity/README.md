# Tap-counter and acceleration agreement during two cube releases

On the shelf release, the physical cube registered a tap increment three packets after the packet containing the low-force pair. The increment was absent from every qualifying simulation. During the held-out pickup set-down, the physical and simulated counters were constant across that same packet window. The measured pickup counter had already advanced in an earlier packet, across a long receipt gap; the matched window only tests subsequent changes.

| Release | Observed relative counter | Matching simulated counter sequences | Best center-sensor impact XYZ error |
|---|---|---:|---:|
| Shelf | 0, 0, 0, 1 | 0 / 54 | 1.62 g RMS |
| Pickup set-down | 0, 0, 0, 0 | 54 / 54 | 1.30 g RMS |

![Cube counter and impact magnitude over matched release windows](comparison.png)

The archived browser replays placed the simulated sensor at the center and 26 alternative chip locations under six packet phases. For each location, two phases produced a pair of slots below 0.05 g in the observed slot positions. All 54 qualifying cases per recording were included. They are variants of the same physical event. Matching the pickup's constant counter did not reproduce its three-axis impact. Moving the simulated chip and varying phase did not recover the shelf increment under these release conditions.

Counter comparisons use changes relative to the first of four complete packets, and XYZ errors use the three slots immediately after the low-force pair. Physical delivery timestamps cannot establish the instant of contact. Initial detector history, unobserved fork contact and unknown release motion remain plausible sources of disagreement. This comparison cannot assign the discrepancy to the tap threshold or to a particular contact material.

Run `python score.py` with NumPy and Matplotlib from this checkout. [Per-case scores](scores.csv) · [Release conditions and input traces](../README.md).
