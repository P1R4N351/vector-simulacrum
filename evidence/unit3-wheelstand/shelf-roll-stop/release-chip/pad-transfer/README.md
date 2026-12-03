# Rubber corner contact time and impact transfer

We varied only the MuJoCo contact time constant of the eight rubber corners from 4 to 32 ms at fixed damping ratio. The center sensor, recorded starting gravity, release conditions, and hard-shell contacts follow the prior camera-constrained browser replay. A larger time constant softens the modeled contact. The 8 ms control reproduces the archived impact errors. Scoring uses signed XYZ over the three retained slots after the observed pair below 0.05 g.

At the previously identified 10 ms shelf phase, the shelf camera travel interval of 11.3–12.1 mm admitted the 8, 12 and 16 ms settings. The 12 ms candidate minimized shelf XYZ error among those. Its pickup evaluation used the archived 0 ms pickup phase. Both phases had previously been identified using the respective recordings, so this tests parameter transfer conditional on alignment. No pickup samples selected the pad parameter.

| Measurement | Existing 8 ms | Shelf-selected 12 ms |
|---|---:|---:|
| Shelf travel at 200 ms | 11.51 mm | 11.71 mm |
| Shelf XYZ RMSE, 10 ms phase | 1.615 g | 1.608 g |
| Pickup XYZ RMSE, 0 ms phase | 1.297 g | 1.289 g |
| Shelf XYZ RMSE, adjacent 15 ms phase | 2.172 g | 2.207 g |
| Pickup XYZ RMSE, adjacent 5 ms phase | 1.719 g | 2.288 g |

The improvement at the primary phases was under 0.01 g in both recordings. Shifting acquisition by 5 ms reversed it in both, including a 0.569 g regression on pickup. Both adjacent phases still reproduced the observed low-force pair. Travel constrains some of this range, but these releases do not resolve a better pad constant than the current one. The canonical model keeps 8 ms.

![Primary phase pad comparison](transfer.png)
![Adjacent phase pad comparison](adjacent-transfer.png)

Run python compare.py and python compare.py --adjacent-phase with the web dependencies, NumPy and Matplotlib installed. [Primary scores](scores.csv) and [adjacent-phase scores](adjacent-scores.csv) include errors for each chip axis.

## Full packet-phase check at 1 ms resolution

The browser model updates the cube sensor filter at every 1 ms physics substep. The cube stores a chip frame every 2 ms, retains one frame per 10 ms tick and sends three slots per packet. The earlier six release timings covered the 30 ms cycle at 5 ms spacing. We delayed the sensor clock by 0–4 ms for each original timing while continuing to feed the filter every substep. This covers all 30 integer phases. Horizontal travel was unchanged across the five clock delays at fixed mechanical initialization (tolerance 1e-9 mm). The eight prior primary and adjacent-phase scores for the two pad settings reproduced to 1e-12 g.

For each release and pad setting, 10/30 phases reproduced the observed pair of slots below 0.05 g in the required positions. With the canonical 8 ms pads, even picking the best qualifying phase after seeing the data gave 1.612 g shelf XYZ impact RMSE and 1.297 g pickup RMSE. The 5 ms grid had given 1.615 g and 1.297 g. Finer packet alignment alone therefore leaves almost all of the error for these two fixed release trajectories.

The 12 ms pads improved 6/10 paired phases on the shelf and 5/10 on pickup, with median paired error changes of −0.004 g and −0.001 g. These phase variants reuse a single event per release. They do not estimate real-world frequency or accuracy. Sub-millisecond impact dynamics and different release conditions remain untested.

![Impact errors across the 30 ms clock cycle](clock.png)

Run python clock.py in the same environment as compare.py. [All 120 release, pad and clock cases](clock.csv), including phases that missed the low-force pair.
