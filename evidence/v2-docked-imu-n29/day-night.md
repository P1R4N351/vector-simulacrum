## Daytime and nighttime variance on the same dock

The original capture host timestamps the passive night recording at 23:26 EST on November 26 and the three daytime recordings at 13:45, 13:47 and 13:52 EST on November 29 (file close times, Toronto local time). SHA-256 comparisons matched the four original capture files to the archived inputs. All four captures are from the same shelf Vector 2.0. Each comparison uses seconds 3 through 43 from the first SDK report, requires continuous dock contact and zero reported wheel speeds, and collapses consecutive identical six-axis readings. Head angles were −21.63° at night and −22.12° by day. Lift heights were 32.00 and 32.68 mm, respectively.

| Accelerometer axis | Night variance (mg²) | Mean daytime variance (mg²) | Day/night |
|---|---:|---:|---:|
| X | 1.917 | 1.962 | 1.02 |
| Y | 1.314 | 1.205 | 0.92 |
| Z | 1.161 | 1.257 | 1.08 |

The night falls within the range of the three daytime captures on every accelerometer axis. Across the same windows, day/night gyro variance ratios are 1.21, 0.96 and 0.96 for X, Y and Z. Daytime means weight each capture equally. Each window contains 158–159 distinct successive readings.

There is one night and one afternoon here. No synchronized occupancy measurement accompanies these files. This comparison addresses the dock, while the earlier twofold change was measured off the dock at spot A. Common motion of a shelf and a shelf-mounted camera, vibration below camera resolution, temperature and ordinary run-to-run variation remain possible. A discriminating comparison would repeat the same spot and heading during independently logged quiet and active periods, including multiple days and nights, with a synchronized stationary reference accelerometer.

[Overlay](day-night.png) · [Per-run results](day-night.csv) · [Analysis](day-night.py)

Across four separate wheelstand recordings the transmitted tap counter changed eight times in the available first six command seconds; running the shipped detector on held Z samples recovered five changes. Counts alone do not establish event-by-event matches. None of the four yielded a qualifying stationary two-second pre-command control with simultaneous cube packets, so none tests room occupancy. [Cube controls](../unit3-wheelstand/tap-controls.csv)
