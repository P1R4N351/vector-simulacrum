## Vector 2.0 docked IMU repeatability

Two independent passive SDK connections to the shelf Vector, 45 seconds each. All 1,500 reports indicated dock contact and zero wheel speeds. Battery queries confirmed platform contact before and after both subscriptions. No control request. Times are monotonic host receipt seconds from each connection. Run B is held out. The older shelf recording supplies a cross-session check.

Replayed each physical receipt schedule on the canonical Vector 2.0 free dock scene in calm mode, initialized at the first recorded head/lift pose and settled for three seconds. Seeds 42 and 43. Each physical trace contains 178 successive distinct six-axis readings including the initial reading, versus 180 in each replay. This measures visible changes at the SDK. The hardware gyro single-report SD across axes/runs was 0.0314–0.0354 deg/s, falling to 0.0140–0.0196 deg/s for means over complete one-second intervals. See the per-axis file for the two replays.

Physical X acceleration fluctuated more than Y or Z on both runs. As a diagnostic, freeze three fresh-sample SDs from A (1.328, 0.998, 1.052 mg). Remove consecutive duplicate acceleration vectors and discard the first 12 fresh readings identically in each recording. Mean absolute error across the three measured SDs on B falls from 0.129 mg with the existing common 1.26 mg amplitude to 0.050 mg. On the older shelf recording it falls from 0.154 to 0.088 mg. This comparison scores noise amplitudes analytically. The overlay uses the unmodified simulator. These measurements cover one resting robot and do not distinguish directional chip noise from motion of the docked body.

[Physical vs replay overlay](overlay.png) · [Report and one-second SDs](scores.csv) · [Transfer scores](transfer.csv)

Run node replay.mjs, then node replay.mjs physical-b.csv canonical-b.csv 43, followed by python score.py and python transfer.py. The latter reads the earlier unit-C.csv from the sibling docked-idle-imu evidence directory.
