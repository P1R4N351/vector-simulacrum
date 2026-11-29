# Does the preceding raise determine where a 52 mm lower stops?

Six of the eight held-out lowers started at the same encoder height to 0.001 mm (63.851 mm). Their settled heights ranged from 50.951 to 53.704 mm. At this encoder resolution the preceding raise height cannot distinguish those outcomes.

![Earlier and held-out start and end heights and per-trial predictions](start-height.png)

We selected 20 unloaded docked moves with the same 64 mm raise and 0.45 s requested lower to 52 mm from the earlier pace-repeat, reissue and near-targets sessions. An ordinary least-squares line predicts settled height using only the last encoder sample before the lower. Its slope was 0.0325 mm/mm over an observed start range of 63.19–65.17 mm. The held-out target-boundary session stayed inside that range. The endpoint for every move is the last encoder sample in the first 0.25 s after the SDK return. Both endpoint and starting packets reported in-position.

| Forecast applied to the eight held-out moves | Mean absolute settled-height error | Following move-or-hold decisions correct |
|---|---:|---:|
| Canonical simulation at the same packet times | 1.55 mm | 4/8 |
| Earlier median endpoint (52.50 mm) | 0.86 mm | 5/8 |
| Earlier mean endpoint (52.33 mm) | 0.90 mm | 5/8 |
| Fitted start-height line | 0.90 mm | 5/8 |

The larger improvement comes from correcting the typical endpoint. Adding start height to the earlier mean reduced mean absolute error by only 0.002 mm. The following decision applies the frozen 5 mm rule to each forecast and the recorded absolute target, comparing it with actual reported motion. That target was chosen relative to the measured endpoint in the physical experiment. It never enters the endpoint predictor. These are endpoint forecasts for one unit, load and command profile. A constant correction has no demonstrated transfer to other targets, loads or speeds, and has not been applied to the simulator.

[Trial predictions](start-height.csv) · [Analysis](start_height.py) · [Physical probe results](README.md)
