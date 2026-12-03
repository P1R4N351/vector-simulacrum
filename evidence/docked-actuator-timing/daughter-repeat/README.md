# Five docked Vectors against the frozen actuator replay

Units 4 and 5 each completed three cycles per joint on their dock. Both reported on-platform before and after. All 30 joint actions, including positioning, returned success. No wheel commands were issued. Eleven of twelve full strokes passed the endpoint and onset checks on unit 4; all twelve passed on unit 5. The first unit 4 head raise missed the endpoint gate. The other three units are the previously recorded docked comparison cohort.

![Five units’ head raises and lowers, each aligned to measured first motion](head.png)
![Five units’ lift raises and lowers, each aligned to measured first motion](lift.png)

Median 10–90% travel durations (ms), measured / matched frozen replay. Each row of each figure retains absolute angle or height. The raw files retain dispatch, acknowledgement and receipt timestamps.

| Unit | Head raise | Head lower | Lift raise | Lift lower |
|---|---:|---:|---:|---:|
| 1 | 366 / 379 | 348 / 378 | 305 / 338 | 336 / 343 |
| 2 | 366 / 375 | 353 / 380 | 327 / 344 | 341 / 338 |
| 3 | 374 / 376 | 361 / 382 | 266 / 345 | 324 / 338 |
| 4 | 344 / 376 | 343 / 380 | 298 / 338 | 310 / 342 |
| 5 | 385 / 378 | 350 / 380 | 349 / 339 | 328 / 344 |

The model began all four moves early on both new units. For lift raises, median dispatch-to-first-motion was 253 ms measured versus 118 ms simulated on unit 4, and 210 versus 148 ms on unit 5. Once moving, their lift raises differed by 51 ms; the replay differed by 1 ms. Head and lift lowering were faster than the replay on both units. These are receipt-clock measurements including transport, and two or three repeats per direction at approximately 60 ms SDK cadence do not identify a per-unit motor constant.

## Reproduce

Use MuJoCo 4.0.1, NumPy and Matplotlib. From the analysis checkout:

```sh
git worktree add --detach ../frozen-actuators 69260a7c67e34506b19f1a2764a0b24466e78925
MPLBACKEND=Agg python evidence/docked-actuator-timing/daughter-repeat/compare.py ../frozen-actuators
```

The analysis reuses the [archived measurement method](../README.md). Head onset uses the first sustained directional pitch-gyro crossing after baseline subtraction. Lift onset uses the midpoint of the first sustained 0.15 mm displacement bracket. Each simulated stroke starts from the measured pose and is sampled on the individual stroke’s receipt times. The frozen replay uses its original level-table setup. At that revision the two generation profiles differ only in display resolution and battery capacity. No parameters were fitted.

[Per-stroke timings and onset brackets](moves.csv) · [Excluded strokes](excluded.csv) · [Unit 4 trace](unit4.jsonl) · [Unit 5 trace](unit5.jsonl). The Go recorder requests continuous behavior control, checks dock contact and voltage before moving, and stops if contact or the telemetry stream is lost. Credentials are passed at runtime and are excluded from the recordings.
