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
