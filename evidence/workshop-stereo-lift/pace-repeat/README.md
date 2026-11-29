# Docked fork rebound at two lowering durations

Eight fresh physical lowers on the workshop robot. All 451 SDK state packets indicated dock contact. Each cycle raised the unloaded fork to 64 mm over a requested 0.60 s, then lowered it to 52 mm. Each action return was followed by a 0.50 s pause. The requested lowering durations followed short, long, long, short, long, short, short, long. Every command succeeded. The fork was lowered at cleanup and charging was verified.

| Requested lower | Recovery by repeat (mm) | Median recovery | Median command to ready |
|---|---|---:|---:|
| 0.45 s | 3.45, 0.00, 0.00, 0.35 | 0.17 mm | 0.908 s |
| 0.75 s | 0.34, 0.35, 2.41, 2.76 | 1.38 mm | 1.357 s |

![Physical height against time for each lower with the first ready packet marked](pace.png)

Recovery is the height gained between the sampled minimum and the first subsequent in-position flag, after first observing the flag clear. Requested duration separated median ready times by 0.45 s. The rebound ranges overlapped, and the largest rebound occurred on a short move. Four repeats per setting on one robot do not establish a monotonic speed effect. These are SDK encoder estimates at host receipt times. There was no independent stereo measurement in this run.

[Physical commands and telemetry](sdk.csv) · [Per-lower results](results.csv) · [Analysis](analyze.py) · [Held-out lift inertia study](../armature/README.md)
