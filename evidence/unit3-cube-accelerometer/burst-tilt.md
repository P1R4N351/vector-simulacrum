# Did the shelf undock disturbance leave the cube tilted?

The largest within-packet acceleration step was 27.25 mg, recorded 3.64 s after the first notification. The nine packets around it accounted for 15.2% of the sum of squared packet peak steps across the 253-packet undock capture. The cube tap count stayed at zero across that window. The apparent gravity direction before and after differed by only 0.059°, with a 0.069° difference from the same baseline to the end of the recording.

![Acceleration step and apparent gravity angle in the undock recording and rest controls](burst-tilt.png)

| Capture | Peak within-packet step | Apparent tilt across peak | Baseline to end |
|---|---:|---:|---:|
| Upright rest | 15.08 mg | 0.028° | 0.012° |
| Side rest | 11.62 mg | 0.036° | 0.016° |
| Undock attempt | 27.25 mg | 0.059° | 0.069° |

For each packet we used the larger of its two adjacent XYZ step lengths. We located the largest peak with room for 36 packets on each side. For the angle, we excluded the peak plus four neighboring packets on either side, averaged the preceding and following 32 packets separately, and compared the two vectors. The dashed line shows that angle; the plotted traces use eight-packet means. Elapsed time is receiver time. These estimates use raw chip axes and a common counts-per-g scale.

As a reference for finite-window variation, scanning the same two-window comparison across all eligible side-rest positions produced a 95th percentile of 0.058°, close to the 0.059° observed across the undock burst. These overlapping windows are descriptive, not independent trials. The clearest signature is a brief acceleration disturbance. The recording gives little evidence of a substantial lasting tilt. Accelerometer gravity cannot resolve yaw or final translation, and this recording has no synchronized contact label. It cannot distinguish vibration of the shelf from contact with the cube. The [stationary model comparison](averaging.md) remains the appropriate sensor baseline.

[All statistics](burst-tilt.csv) · [Reproduction script](burst_tilt.py)
