# Independent docked repeat of the lift-delay test

![Lift encoder against time from SDK dispatch, six full strokes per unit](lift-repeat.png)

The candidate was fixed at +120 ms on lift dispatch before these recordings. Three full raises and three lowers per unit passed the same endpoint gate. Both robots remained on their chargers through the test. These are new sessions on the same two robots, using the same recorder and replay as the [first pass](../README.md).

| Lift metric | Unit 4 canonical | Unit 4 +120 ms | Unit 5 canonical | Unit 5 +120 ms |
|---|---:|---:|---:|---:|
| First-motion mean absolute error (ms) | 153 | 86 | 131 | 49 |
| 10–90% travel mean absolute error (ms) | 21 | 21 | 32 | 48 |
| Signed half-travel timing error (ms, positive = late) | +11 | +133 | +44 | +166 |
| Mean per-stroke height RMSE during first second (mm) | 2.17 | 11.70 | 4.12 | 13.82 |

**Reject a uniform 120 ms lift dispatch delay.** It improves the 0.15 mm onset metric on both robots, but delays the middle of the stroke and increases the height error across the first second on all-unit averages. The waveforms support investigating the small movement near the stop and how the SDK reports it. These measurements alone do not separate mechanical preload from simulated contact or encoder reporting. Head commands were an unchanged control. Three head strokes missed the endpoint gate. The samples resolve motion at SDK cadence; reported times include command transport.

[Individual strokes](scores.csv) · [Excluded strokes](excluded.csv). From the parent directory:

```sh
node canonical.mjs 0 both holdout1
node canonical.mjs 120 lift holdout1
MPLBACKEND=Agg python holdout1/score.py
```
