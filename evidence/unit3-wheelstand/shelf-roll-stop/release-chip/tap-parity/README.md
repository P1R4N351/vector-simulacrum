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

## Why the simulated shelf counter stays flat

The nominal center-chip simulations count a tap on the release itself. At shelf packet phase 10 ms, the first chip frame drops by 7,784 Z counts, arming the detector. The next frame completes the firmware's negative-first tap condition, and suppression starts. The later 28,860-count step near 94 ms arrives with 35 suppression frames remaining. The first counted tap precedes the packet used as the comparison anchor and disappears when the counter is rebased there.

The physical shelf counter had already advanced before the low-force pair. To test sensitivity to this unknown history, the same simulated Z frames were replayed with every initial post-tap suppression value from 0 to 80 frames, keeping the release trajectory, chip location and detector rules fixed. For the shelf, 14–49 frames at phase 10 ms and 15–50 frames at phase 15 ms recover the measured four-packet sequence. For the pickup, 73/81 and 78/81 initial states reproduce the flat sequence at phases 0 and 5 ms. These are discrete sensitivity cases; the physical detector state at release was unobserved. Changing the initial condition leaves the XYZ discrepancy intact.

![Sensitivity to prior tap history](history.png)

Reproduce in the shelf-roll-stop directory with the web dependencies installed:

```sh
d=release-chip/tap-parity
for run in shelf pickup; do
  VECTOR_PACKET_CSV="/tmp/$run-tap-check.csv" VECTOR_RELEASE_DETECTOR_CSV="$d/$run-frames.csv" node browser_impact_slip.mjs "$run" --rotation-sweep --camera-midpoint
done
node "$d/history.mjs" /tmp/shelf-tap-check.csv /tmp/pickup-tap-check.csv
MPLBACKEND=Agg python "$d/plot_history.py"
```
