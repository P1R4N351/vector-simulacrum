# How long after a rebound does the lift report in position?

On the November 29 stereo repeat, the first upward encoder step during a lower gave 48, 179 or 239 ms of advance notice before the in-position flag. The other three lowers showed no detectable rebound. Adding the previous session's median 124 ms delay produced 82 ms mean absolute timing error on the three observable rebounds. Predicting the previous rebound trials' median completion time from the command alone gave 78 ms on those same moves.

![Observed interval from first encoder rebound to in-position](delay.png)

| Session | Lowers | Rebound detected before ready | Rebound-clock MAE | Command-clock MAE |
|---|---:|---:|---:|---:|
| Held-out November 29 repeat | 6 | 3 | 82 ms | 78 ms |
| Varied requested duration | 8 | 5 | 49 ms | 63 ms |
| Varied preceding raise height | 8 | 4 | 30 ms | 89 ms |
| Varied lower target | 8 | 1 | 67 ms | 478 ms |

Five of the six November 27 calibration lowers contributed. After the in-position bit clears, the detector maintains a running minimum. It triggers when that minimum is below the target and the reported height rises at least 0.30 mm above it. Both forecasts use only the five calibration rebound trials. The command-clock baseline predicts 1.279 s after command. The rebound-clock forecast can only be issued after the upward step. Across the four test sessions this gave advance notice on 13 of 30 lowers. The single target-crossover rebound carries little weight on its own.

A retrospective check of the final encoder step also gave no consistent dwell. On the six repeat moves the time from the last step of at least 0.30 mm to the flag ranged from the same packet to 103 ms. These intervals use SDK receipt time, with roughly 60 ms between state reports. They bound what can be reproduced from that stream. They do not identify the firmware timer, mechanical rest time or sensor acquisition phase. A fixed post-rebound delay does not meet a 5% timing tolerance consistently on this evidence.

[All trial rows](trials.csv) · [Reproduction script](measure.py) · [Independent stereo repeat](../recovery-repeat/README.md). Run python measure.py with NumPy and Matplotlib.
