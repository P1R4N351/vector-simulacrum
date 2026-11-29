# Can early encoder motion predict the fork rebound on a later day?

The early-motion rule forecast a rebound on all six November 29 lowers. Three actually rebounded. Predicted time to the first in-position packet had 279 ms mean absolute error, compared with 239 ms for always predicting the earlier session median. The forecast errors on the three missed fast trials were +595, +599 and +356 ms. The other three timing errors were 8–61 ms in absolute value.

![Six held-out encoder trajectories compared with the selected earlier moves](forecast.png)

Training used only the [six November 27 stereo lowers](../recovery/README.md). The [existing early-motion rule](../lower-shape.md) samples the latest available height every 50 ms from 200 to 600 ms after command, computes the mean absolute height difference to each training trajectory, and transfers the outcome of the closest one. Dots mark the first in-position report. Shading shows the time available to the predictor. Only one of the six training examples was a fast lower with zero measured rebound, and none of the held-out trajectories selected it. This helps explain the forecasts, but six training examples are insufficient to conclude that early motion carries no information.

Starting posture alone also failed to separate outcomes. Trials 2 and 3 began at the same reported 62.85 mm but recovered 2.41 and 0 mm respectively. Trials 4–6 all started at 63.52 mm and recovered 0, 1.38 and 0 mm. Posture is the median of the 200 ms before command. Predicting from the nearest earlier posture (rounded to 0.01 mm, averaging ties) gave 324 ms timing MAE. These within-pose comparisons make a deterministic mapping from reported start height to rebound inadequate for this recording. The underlying mechanical states could still differ.

[Held-out measurements](README.md) · [Per-trial forecasts](forecast.csv) · [Reproduction script](forecast.py). No coefficients were fitted on the repeat. These diagnostics use physical telemetry and do not establish simulator accuracy.
