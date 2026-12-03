# How well does the shelf recording constrain release clearance?

The clearance is the initial vertical distance from the lowest simulated cube corner to the shelf. At the previously camera-constrained roll and horizontal speed, 3.00 and 3.75 mm both pass the shelf travel check. Their simulated travels were 11.51 and 11.82 mm, respectively, inside the camera estimate of 11.3–12.1 mm. Of the five heights tested from 1.5 to 4.5 mm, the other three fell outside that interval. The clearance is specific to the chosen release orientation and velocities.

With the original two-low-slot criterion, 3.75 mm gave lower median three-slot XYZ impact error on the shelf (1.66 vs 1.76 g) and the separate pickup (1.43 vs 1.67 g). Those medians use all eligible integer-ms packet phases for each clearance, which can differ between settings. Phase counts describe model sensitivity and are not independent repetitions. Both predictions still have substantial residual error.

![Clearance, shelf travel and impact error](clearance.png)

## One additional slot changes the interpretation

Measured specific-force magnitudes over the preceding slot, the low pair and the first impact slot were **1.354, 0.022, 0.012, 1.474 g** on the shelf and **0.036, 0.036, 0.033, 0.382 g** during the pickup set-down. The preceding pickup sample is the final slot of the immediately preceding received packet. Packet completeness is unverified. The four-slot test classifies each magnitude above or below the same 0.05 g threshold. The simulation also exports the final pre-release packet to preserve the preceding slot when the pair falls in its first post-release packet.

| Clearance | Shelf phases matching all four slots | Shelf median XYZ RMSE | Pickup phases matching all four slots | Pickup median XYZ RMSE |
|---|---:|---:|---:|---:|
| 3.00 mm | 10/30 | 1.76 g | 0/30 | — |
| 3.75 mm | 7/30 | 2.15 g | 3/30 | 1.28 g |
| 4.50 mm | 5/30 | 2.50 g | 5/30 | 1.34 g |

Among these discrete camera-compatible heights, only 3.75 mm could produce the measured four-slot pattern on both releases; the shelf's impact amplitude fit worsened under that criterion. The two releases need not have the same actual clearance. Keep the recorded three-low-slot pickup pattern as a validation target, and treat clearance as an event-specific uncertainty. A third physical event or a direct clearance measurement would test generalization.

Run python clearance.py in the pad-transfer environment. [All 300 cases](clearance.csv).
