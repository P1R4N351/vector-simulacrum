# Lift hold-power release at the start of a stroke

![Held-out repeat threshold errors](transfer.png)

The browser simulator clears the accumulated holding correction when the host requests a new lift target. The new lift profile travels through the servo delay queue. This experiment clears the correction when the first changed profile sample reaches the servo. It uses the same contact geometry, gains, command delay, and encoder reporting as the canonical model. It isolates the reset's timing. The actual unloaded fork and the motor controller were not independently instrumented in these sessions.

| Second recorded session | Canonical onset MAE at 0.15 mm | Servo-timed reset | Canonical / candidate first-second height RMSE |
|---|---:|---:|---:|
| Unit 4 raise | 135 ms | 61 ms | 2.46 / 2.47 mm |
| Unit 4 lower | 172 ms | 119 ms | 1.88 / 1.87 mm |
| Unit 5 raise | 81 ms | 40 ms | 3.81 / 3.80 mm |
| Unit 5 lower | 182 ms | 99 ms | 4.42 / 4.42 mm |

Across 42 accepted full strokes from five units and seven sessions, the reset moved 30 of the simulated 0.15 mm crossings. All 42 simulated 2 mm crossings and all 42 simulated 30 mm crossings remained in the same SDK sample brackets. On the second sessions, the canonical 2 mm crossing still had 41–61 ms mean absolute error depending on direction and unit. Delaying the reset explains part of the apparent early movement. There is no evidence here that it fixes the entire onset discrepancy.

The attached CSV records all seven thresholds, absolute starting height, pre-command peak-to-peak range, and first-second height RMSE. All thresholds use the same first sustained two-sample test and bracket midpoint. The historical endpoint qualifications are reused. Results at high thresholds should be interpreted at SDK cadence. The second-session data were previously used to reject a global delay and are a retrospective check of this new mechanism.

Run from the parent folder after generating the canonical baseline files as described there:

```sh
node canonical.mjs 0 both original servo-reset
node canonical.mjs 0 both holdout1 servo-reset
MPLBACKEND=Agg python stop-release/score.py
```

The candidate is confined to the replay harness pending evaluation of short moves, cancellation and interrupted commands.
