## Paired stationary cube and robot measurements

The six-hour November 23 robot recording has cube packets for only 72 seconds near its start. None overlaps the matched afternoon and evening periods. These separate recordings test whether the two accelerometers had a common instantaneous signal under stationary conditions.

The first two pairs were recorded November 21 around 18:03 and 18:40 EST. The third was newly captured November 29 around 14:12 EST. The SDK required behavior control for the cube connection. The third capture acquired default priority, issued no motor commands, and disconnected the cube afterward. All analyzed robot samples show dock contact, zero wheel speeds and stable head and lift encoders. Cube placement and room occupancy were not independently observed. The fresh cube counter held at 78. Both pod quiet mode and the Home Assistant quiet switch were confirmed after capture.

The first and last seconds were excluded. Compare the magnitude of the packet-mean XYZ specific force with the nearest fresh six-axis robot report, allowing 40 ms difference on their common host receipt clock. The matching starts at each robot report. Sensor conversion uses 8192 counts/g for the cube and 9.80665 mm/s² per mg for the robot. Shifted comparisons rotate the aligned cube series by one-quarter through three-quarters of the record; displayed percentiles are descriptive, without a significance claim.

| Pair | Cube packets | Matched robot reports | Head–cube correlation | Middle 95% of shifted correlations |
|---|---:|---:|---:|---:|
| November 21, first | 305 | 122 | −0.081 | −0.169 to 0.116 |
| November 21, repeat | 300 | 130 | 0.116 | −0.101 to 0.164 |
| November 29 | 1,456 | 707 | 0.067 | −0.073 to 0.063 |

The fresh zero-lag correlation is just above its shifted range, but it explains under 0.5% of the variance in aligned magnitudes. Its sign also varies across sessions. These short recordings show little shared instantaneous magnitude variation. Horizontal vibration can be weak in the gravity-dominated magnitude, and unknown sensor and Bluetooth delays can attenuate correlation. This does not identify occupancy or explain the six-hour variance pattern.

[Traces](paired.png) · [Scores](paired.csv). Run python compare.py with the adjacent relative-time CSVs. The fresh recorder's reader thread reported a closed output file during teardown after disconnection. The archived usable stream spans 52.82 s, and the analysis omits both boundaries.
