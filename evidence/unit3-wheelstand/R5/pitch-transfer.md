# Does measured chassis pitch predict the cube's change in apparent gravity?

On the last two R5 reverses, a rigid gravity prediction driven by SDK chassis pitch averaged 0.83° of directional error across 70 cube packets. Holding the pre-move cube direction constant gave 0.66°. The measured pitch excursions were also too small to explain the largest apparent deflections, regardless of mounting azimuth.

![Apparent direction change at the cube beside the magnitude predicted from chassis pitch](pitch-transfer.png)

| Reverse | Measured peak change | Pitch-predicted peak | Constant direction MAE | Pitch-driven MAE |
|---|---:|---:|---:|---:|
| 1, fit | 4.35° | 0.47° | 1.12° | 0.95° |
| 2, fit | 1.52° | 0.30° | 0.82° | 0.89° |
| 3, held out | 1.27° | 0.15° | 0.70° | 0.78° |
| 4, held out | 1.47° | 0.43° | 0.63° | 0.88° |

We use the mean cube gravity direction and mean SDK pitch during the 29–31.5 s hold. The model rotates the reference gravity vector through the measured pitch difference with unit gain. A single unknown horizontal rotation axis remains. We searched its azimuth in 1° steps, minimizing squared angular separation on reverses 1 and 2, and froze that axis for reverses 3 and 4. This fitted azimuth indexes a basis perpendicular to gravity, with no absolute shelf heading implied.

Cube packets and interpolated pitch predictions use identical trailing eight-packet vector averages. The plot displays angular distance from the pre-move direction; the score compares full three-dimensional directions and penalizes deflection in the wrong plane. Even allowing the predicted direction to point optimally at each sample leaves mean angular errors of at least 0.60° and 0.35° on reverses 3 and 4 from amplitude mismatch alone.

The SDK pitch estimate, packet receipt timing, translational acceleration, roll, and relative cube motion are all relevant. This gravity-only test on one pickup does not separate them. It rules against substituting SDK pitch alone for the carried-cube sensor dynamics in these reverses.

[Per-move scores and amplitude lower bounds](pitch-transfer.csv) · [Analysis](pitch_transfer.py) · [Earlier MuJoCo comparison](frozen-tilt.md) · [Carry footage](carry.mp4)
