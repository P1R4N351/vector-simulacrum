# Physical pickup and roll of an unpowered cube

A workshop Vector left its dock, acquired a cube by its visual marker, picked it up, placed it on the ground and rolled it. No cube battery was installed. The SDK supplied both the robot telemetry and the intermittent cube observations.

| Action | SDK outcome | Lift travel, min–max | Cube evidence |
|---|---|---|---|
| First pickup | Success in 14.27 s | 31.3–92.3 mm | Robot reported carrying the target ID in 46 samples. The marker disappeared during the raise. Set-down subsequently returned success. |
| Roll | Success in 5.34 s | 30.6–91.8 mm | From first to last visual observation inside the command, the same cube rotated 90.53° and its center moved 26.0 mm horizontally in the same pose origin. |
| Second pickup | Interrupted | 28.6–40.9 mm | One visual observation, no carried-object ID. A sustained cliff flag and stationary wheels ended the series. Duration in scores.csv includes the stationary tail through recorder shutdown. |

The amber shading on the lift plots marks the cliff flag. Gyro is measured in the moving head. Cube positions and orientations are optical estimates in the SDK world frame; points are only shown when observed. Each panel's rotation uses its first visible quaternion as reference. The successful roll had a gap of about three seconds in marker observations around contact. The endpoints constrain the net rotation; its time course during that gap remains unknown.

## Record format

The first two columns of trace.csv are host monotonic seconds from recorder start and event kind. State rows contain lift height (mm), gyro x/y/z (rad/s), carried ID (-1 = none), left/right wheel speed (mm/s), SDK status word, chassis world x/y (mm), yaw (rad), origin ID and head angle (rad). Seen rows contain object ID, object type, world x/y/z (mm), quaternion w/x/y/z, origin ID, and native vision timestamp. Begin and end events identify SDK commands, with result code where provided. The interrupted action has no end event. Use plot.py with NumPy and Matplotlib and summarize.py with NumPy to reproduce the overlay and scores.
