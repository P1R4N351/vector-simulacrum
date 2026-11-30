# Docked physical cube light and head-angle trials

The shelf Vector 2.0 connected to its cube by Bluetooth and commanded six four-second light intervals while on the dock. A native cube notification monitor captured 916 three-sample accelerometer packets in the recording, including 664 during the six scored intervals. The head moved between nominal 0° and 15°. The SDK subscribed to robot_observed_object; it delivered zero such events. This counts SDK notifications in this configuration; it does not establish optical visibility or detection performance at other placements. Two corrected shelf-camera views confirmed the robot on the dock and showed the cube near the wall in one view. This experiment issued no wheel or lift commands. The initial idle battery reading was 3.59 V, below the pod's off-dock trial threshold. At disconnect the SDK reported dock contact and charging false. The operator's Home Assistant quiet switch was restored and the pod confirmed quiet active.

![Cube packet magnitude and head position](docked-cube.png)

| Head target | Light command | Packets | Mean magnitude (mg) | Packet SD (mg) |
|---:|---|---:|---:|---:|
| 0° | off | 113 | 971.48 | 1.85 |
| 0° | green | 107 | 971.39 | 1.56 |
| 15° | green | 106 | 971.44 | 2.01 |
| 15° | off | 114 | 971.50 | 1.97 |
| 0° | off | 113 | 971.42 | 1.67 |
| 0° | green | 111 | 971.59 | 1.87 |

Magnitude is averaged over the three slots per packet. All received accelerometer packets had tap count 78. The green-minus-off differences within the three head-position pairs were −0.09, −0.06 and +0.17 mg. The signs varied across repeats. Light states are command labels. This series did not independently time the optical transitions. The results describe this docked placement; there was no pickup or fork–cube impact in this recording.

[Cube packets](cube.csv) · [Robot and command receipts](robot.csv) · [Analysis](analysis.py). Times share a relative host receipt clock. State columns a–e hold head radians, lift mm, wheel speeds in mm/s and status bits. Start/end columns a–b hold head target in degrees and the green-light flag.

The raw monitor reader reported a closed file during teardown after the final scored window. The packet table contains only complete 20-byte accelerometer messages. One SDK wheel reading after the last interval reported −3 mm/s on the left; all six scored intervals had zero reported wheel speeds.
