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

## Predicting suppression from the preceding tap

The last observed counter increment before the low-force packet was three received packets earlier on the shelf and one earlier on pickup. Under continuous nominal acquisition, each packet spans 15 chip frames. The registering frame leaves 79 frames of suppression. Counting forward from each possible registering frame to release bounds the initial suppression without using the later counter values. The release alignment still uses the low-force acceleration pair; this is a conditional retrospective check of the counter, not an independently timed prediction of the impact.

| Recording | Packet phase | Remaining suppression at release | Positions predicting the complete four-packet counter change |
|---|---:|---:|---:|
| Shelf | 10 ms | 60–88 ms | 15/15 |
| Shelf | 15 ms | 56–84 ms | 15/15 |
| Pickup | 0 ms | 130–158 ms | 15/15 |
| Pickup | 5 ms | 126–154 ms | 15/15 |

These comparisons include whether the counter advanced by the first aligned packet. The shelf trace predicts one later increment and the pickup trace predicts none. The 15 positions represent uncertainty within one packet, not independent events. This assumes the observed preceding change occurred within its reporting packet. Extra unobserved packet periods between that event and the aligned packet shorten the inferred suppression: with two such periods the shelf sequence matches only 1/15 and 0/15 positions. The pickup sequence survives two extra periods at both phases. There is no independent chip acquisition timestamp to establish packet completeness. A long receipt gap may represent batching or missing data.

![Sensitivity to missed packet periods](preceding.png)

Run `python preceding.py` after generating history.csv. [Per-phase results](preceding.csv). For replay of these two releases, preceding counter history explains the shelf tap discrepancy with frozen contact parameters. The acceleration discrepancy remains.
