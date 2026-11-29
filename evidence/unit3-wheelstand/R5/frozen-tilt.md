# Does the turn-derived tilt response transfer to four straight reverses?

In a separate physical pickup, the median apparent tilt stayed between 31.51° and 31.82° through four reverse commands. Predicting the pre-move hold throughout had 0.35° mean absolute error over 143 cube packets. A rigid carry initialized from the same hold gave 1.28°. Attenuating its angle excursion by the 0.414 gain fitted to the earlier turn reduced error to 0.72°.

![Four physical reverses and the hold following them alongside five predictions](frozen-tilt.png)

| Prediction | Four reverses, packet-weighted MAE | Post-reverse hold MAE |
|---|---:|---:|
| Constant pre-move reading | 0.35° | 0.30° |
| Tilted rigid carry | 1.28° | 1.01° |
| Frozen gain | 0.72° | 0.59° |
| Rigid, pre-move baseline aligned | 0.69° | 0.26° |
| Frozen gain, pre-move baseline aligned | 0.46° | 0.28° |

The rigid model has both a static offset and excess variation. Aligning its smoothed median with the physical median during 29.5–31.5 s improved the final hold and removed part of its reverse error. Even after alignment the constant prediction had the smallest pooled reverse error. The attenuated, aligned response improved on the constant for the first reverse only. The gain is a diagnostic on apparent angle, and its value has no direct interpretation as grip stiffness.

The replay uses R5 wheel speeds, initial head and lift, the carried 50 g cube fixture and its simulated accelerometer. The 29–31.5 s physical hold supplies the initial gravity direction; yaw about gravity remains unconstrained. We use the shortest rotation with no additional yaw. The initial 32 distinct packets supply the shelf reference. Successive duplicate payloads are removed as in the original R5 packet analysis. Sensor predictions are interpolated to physical receipt times and all traces use the same trailing eight-packet average. The final 38–39.5 s rest interval falls inside the set-down action, before the recorded release. This tests four commands within one independent pickup, not four independent grips.

[Per-move scores](frozen-tilt.csv) · [Replay script](frozen_tilt.py) · [Earlier turn calibration](../../unit3-cube-accelerometer/turn-tilt.md) · [Physical carry footage](carry.mp4)
