# Can rest thresholds distinguish a physical cube carry from a shelf disturbance?

During the two video-confirmed loaded turns, all 48 cube packets showed a change in apparent gravity direction beyond the stationary calibration range. The median was 30.0°. The undock disturbance peaked at just 0.348°, yet five of its 221 eligible packets exceeded both stationary thresholds. Joint threshold crossings alone would falsely label some shelf disturbance as a carry if used as a grip detector.

![Within-packet acceleration step and trailing mean apparent tilt against recorded action times](carry-signature.png)

| Window | Eligible packets | Median apparent tilt | Step above limit | Tilt above limit | Both |
|---|---:|---:|---:|---:|---:|
| Separate undock attempt | 221 | 0.071° | 9 | 29 | 5 |
| Before pickup | 72 | 0.045° | 3 | 0 | 0 |
| Pickup command | 235 | 28.82° | 111 | 172 | 106 |
| Loaded turns | 48 | 30.00° | 44 | 48 | 44 |
| Placement command | 81 | 25.27° | 50 | 54 | 48 |
| First 0.9 s after disconnect request | 22 | 0.105° | 14 | 9 | 8 |

Each recording's first 32 packets supplied its reference gravity vector. Subsequent packets supplied the largest adjacent-slot XYZ acceleration step and the angle between the reference and the trailing eight-packet vector mean. The limits were the largest observed values in the upright and side rest recordings: 15.08 mg and 0.115°. The two evaluation recordings did not enter those limits. Vertical guides mark pickup start, pickup end, placement start and placement end. Individual slot steps partly reflect contact impulses or vibration, and the apparent tilt also responds to translational acceleration. Receipts are batched. Packet counts within one action are correlated.

The recording contains one filmed pickup followed by two turns and placement. The post-placement window overlaps the start of the robot's docking command. Its median apparent tilt returned near baseline while several packets still crossed both thresholds. These observations provide a carry-and-release sensor trace for checking the simulated grip. They do not establish a universal grip classifier or identify the instant of fork engagement.

[Per-window metrics](carry-signature.csv) · [Analysis](carry_signature.py) · [Footage](pickup.mp4) · [Original carrying and placement traces](README.md) · [Undock disturbance](burst-tilt.md)
