# Does reissuing the lift target correct the settled position?

On four physical repeats of the same 52 mm command, the unloaded encoder held its preceding value throughout the next 1.6 s, including when the fork had settled 1.70 mm high. The four matched wait windows were equally stationary. The in-position flag stayed asserted in every sampled window. MuJoCo reproduced the stationary response on all eight, but predicted a single settled height.

![Encoder traces on the same time and height scales, for repeated commands and waits](reissue.png)

| Quantity | Physical SDK | Canonical replay |
|---|---:|---:|
| Height before a repeat | 50.95–53.70 mm | 51.30 mm |
| Height before a wait | 53.02–53.70 mm | 51.30 mm |
| Largest sampled excursion after the marker | 0.00 mm | 0.00 mm |
| Elapsed time for repeat to return | 102–133 ms (SDK round trip) | 0 s (internal action duration) |

Each docked cycle raised the fork to 64 mm in a requested 0.60 s, waited 0.50 s after the return, and lowered to 52 mm in a requested 0.45 s. At 0.25 s after that return we either sent 52 mm again or marked the start of a wait. The order was repeat, wait, wait, repeat, wait, repeat, repeat, wait. Every action succeeded. All 602 physical SDK state packets indicated dock contact. The fork was lowered after the run and charging verified.

The discrepant height was already present before the repeat. A model that nudged the reported height toward target after every successful duplicate would introduce motion absent from these records. This single-unit encoder experiment cannot resolve sub-encoder motion or distinguish a duplicate-command shortcut from an ordinary position tolerance. Physical round-trip time includes SDK transport and scheduling. The simulator timer measures the internal action only.

[Physical packets and command markers](sdk.csv) · [Canonical simulation packets](replay.csv) · [Simulation command returns](returns.csv) · [Per-window excursions](excursions.csv) · [Replay script](replay.py) · [Analysis](compare.py)
