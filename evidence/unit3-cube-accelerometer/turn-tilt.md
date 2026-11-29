# Does the carried cube keep its tilt through the reversal?

The filmed cube remained tilted on both loaded turns. The outward median apparent tilt was 30.28° and the return median was 30.00°. Replaying the measured wheels with a level rigid payload missed the return by 28.37° mean absolute error. Orienting the rigid payload from the pre-turn accelerometer reduced that error to 2.35°, although a constant pre-turn reading was closer at 1.63°.

![Physical and simulated apparent tilt through the two loaded turns](turn-tilt.png)

| Prediction | Outward mean absolute error | Return mean absolute error |
|---|---:|---:|
| Level rigid carry | 27.52° | 28.37° |
| Rigid carry at measured pre-turn attitude | 1.70° | 2.35° |
| Constant pre-turn reading | 1.75° | 1.63° |
| Dynamic response scaled on outward turn | 1.51° | 1.93° |

We used the existing measured-wheel MuJoCo replay with its 50 g payload rigidly attached to the fork. Each simulated cube packet mean was interpolated onto the physical receipt clock. We used the same trailing eight-packet average for each prediction and computed the angle from the physical shelf reference (the first 32 packet means). Tilted initialization used only samples 1.7 to 0.2 seconds before the first loaded turn. The outward and return windows contained 28 and 20 packets. Smoothing spans the command boundary, and radio batching limits timing precision.

For an additional transfer check, we multiplied the dynamic tilt excursion from the pre-turn constant by a gain constrained to [0,1]. Least squares on the outward turn selected 0.414. On reversal it improved on full rigid response but still exceeded the constant baseline error. This diagnostic gain is applied to apparent angle; it does not measure grip stiffness. The test supports retaining the observed starting orientation when replaying this event. A universal fork mounting angle or grip response would require independent pickups. The two turns share one engagement.

[Per-turn scores](turn-tilt.csv) · [Replay and analysis](turn_tilt.py) · [Physical capture](carry-signature.md) · [Original XYZ comparison](README.md)
