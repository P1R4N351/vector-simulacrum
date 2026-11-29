## Six hours on the shelf, November 23

The W35 recording spans 13:00–19:00 Toronto time (EST). Of 360 clock minutes, 315 passed matching criteria, contributing 314,990 SDK state reports. Every included minute had continuous reported dock contact, zero wheel speeds, head within 0.1° of 3.313° and lift within 0.1 mm of 32 mm. Require at least 950 reports spanning 58 seconds. Compute sample variance within each minute after collapsing consecutive duplicate six-axis vectors. The windows are contiguous and temporally correlated.

| Median within-minute variance | 14:00–16:00 (120 min) | 17:00–19:00 (115 min) | Evening / afternoon |
|---|---:|---:|---:|
| Acceleration X (mg²) | 2.352 | 2.048 | 0.87 |
| Acceleration Y (mg²) | 2.065 | 1.304 | 0.63 |
| Acceleration Z (mg²) | 1.598 | 1.214 | 0.76 |
| Gyro X ((°/s)²) | 0.001844 | 0.001064 | 0.58 |
| Gyro Y ((°/s)²) | 0.001285 | 0.001117 | 0.87 |
| Gyro Z ((°/s)²) | 0.001486 | 0.001393 | 0.94 |

Restricting to minutes with identical status word 1055488 throughout leaves 99 afternoon and 104 evening minutes. Their acceleration ratios are 0.89, 0.63 and 0.79. Gyro ratios are 0.57, 0.88 and 0.94. As the plot shows, the variance fluctuates within the afternoon. A uniform day/night switch would miss that variation.

This is an early-evening comparison within a single recording. Occupancy, footfalls and shelf vibration were not independently measured. Median reported pitch also differed slightly across periods (about −5.36° vs −5.31°). The active SDK feed supplied fresh readings near the SDK report rate during the matched periods, unlike the slower calm-mode records used for the separate late-night comparison. Pooling those two datasets would confound reporting mode and head position.

[Full time series of minute variances](variance.png) · [Minute-level measurements](minutes.csv). The raw W35 JSONL remains on the capture host. For reproduction run `python extract.py INPUT.jsonl | gzip > full.csv.gz`, then `python minute-variance.py full.csv.gz`. The public table contains only retained minute statistics. The status field is −1 if more than one status word occurred in the minute.
