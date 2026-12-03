# Short lift lowers on two additional docked Vectors

Each robot completed six 44 → 32 mm lowers (three at 132 ms and three at 600 ms) interleaved with six 44 mm positioning raises. All 24 actions returned success. All 883 SDK state packets reported dock contact. A continuous SDK override covered each session. The capture records commands, acknowledgements, battery, lift and head encoders, three gyro axes, wheel speeds, and status. The simulator used the recorded cue times and initial pose without refitting. Unit numbers follow the five-robot actuator comparison.

![Short lift lowers, paired on the SDK receipt clock](overlay.png)

| Unit | Request | Time to 0.7 mm of descent, robot / sim | Median paired excess sim time through 41–38 mm | Largest single-packet descent, robot / sim |
|---|---:|---:|---:|---:|
| 4 | 132 ms | 150 / 85 ms | +16 ms | 9.6 / 6.2 mm |
| 4 | 600 ms | 293 / 78 ms | +8 ms | 4.1 / 2.8 mm |
| 5 | 132 ms | 106 / 53 ms | +18 ms | 11.7 / 6.2 mm |
| 5 | 600 ms | 252 / 35 ms | +75 ms | 4.8 / 1.4 mm |

Values are medians of three trials per cell. Time to first descent uses the first interpolated crossing 0.7 mm below the pre-command median. The previous workshop data suggested about 85 ms excess sim time in the 41–38 mm band on slow lowers. The size transferred unevenly. Every individual band-error interval here included zero when bounded by adjacent SDK packets. The timing of the initial descent was more consistently discrepant. Slow commands on both physical units started near 43.3 mm while the simulated lift started near 44.7 mm. The larger measured steps could reflect physical release, encoder reporting, or both. No independent fork position was recorded. A shared time shift cannot change packet step size.

Each unit folder includes the original JSONL, converted recording, frozen replay and simulated action returns. To reproduce, from this folder run `python convert.py unit4/trace.jsonl unit4/recording.csv` and repeat for unit5. Pass each unit folder (with trailing slash) to `workshop-joints-20261127/lift-duration/replay.mjs` relative to that script, then run `MPLBACKEND=Agg python compare.py`. The Go capture uses the SDK dependencies from the parent folder.
