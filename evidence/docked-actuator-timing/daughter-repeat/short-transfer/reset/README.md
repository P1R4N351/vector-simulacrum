# Prospective short-stroke test of delayed hold reset

The servo reset variant and both command durations were fixed before these two robots' short-stroke sessions. Replay used the recorded initial conditions and command cues, with no refitting. There are three lowers per robot and duration. The figures show absolute fork heights. Each threshold is an interpolated first crossing relative to that trace's pre-command median. Endpoint is median height 0.85–1.05 s after the command. Absolute-height RMSE covers the first 1.05 s.

![Paired encoder and simulated lifts](overlay.png)

| Unit | Request | Mean absolute 0.7 mm crossing error, frozen → delayed | Mean absolute 41–38 mm traversal error | Mean per-move height RMSE |
|---|---:|---:|---:|---:|
| 4 | 132 ms | 64 → 11 ms | 34 → 28 ms | 1.44 → 1.41 mm |
| 5 | 132 ms | 70 → 15 ms | 13 → 12 ms | 1.79 → 1.69 mm |
| 4 | 600 ms | 208 → 138 ms | 48 → 48 ms | 1.00 → 1.05 mm |
| 5 | 600 ms | 217 → 122 ms | 75 → 79 ms | 1.24 → 1.31 mm |

The fast onset discrepancy largely disappears under this metric on both units. The remaining fast errors are smaller than one typical SDK packet interval. Slow moves retain substantial onset error and their absolute-height RMSE increases on both units. Mean absolute endpoint errors round to the same values under both models (0.23–0.85 mm). The candidate stays experimental. These unloaded moves do not identify the physical mechanism or test reversals during an active profile.

[Trial-level errors](scores.csv) use signed simulated minus measured values except RMSE. The original physical recordings and initial frozen replay are in the parent directory. From evidence/workshop-joints-20261127/lift-duration, reproduce with:

```sh
transfer=../../docked-actuator-timing/daughter-repeat/short-transfer
for unit in unit4 unit5; do
  VECTOR_REPLAY_OUTPUT="$transfer/reset/$unit/" VECTOR_REPLAY_DELAYED_RESET=1 node replay.mjs "$transfer/$unit/"
done
MPLBACKEND=Agg python "$transfer/reset/score.py"
```
