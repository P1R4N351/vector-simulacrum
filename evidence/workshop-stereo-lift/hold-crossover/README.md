# Does holding the raised fork longer prevent rebound?

Sixteen new physical lowers were recorded on the dock under the workshop stereo camera. Both hold conditions produced **six encoder rebounds in eight lowers**. Increasing the delay after the preceding raise from 0.1 s to 1.5 s did not suppress rebound in this run.

| Delay after raise returns | Trials | Encoder rebounds | Median recovery from minimum | Median time to first in-position flag |
|---|---:|---:|---:|---:|
| 0.1 s | 8 | 6 | 2.07 mm | 1.129 s |
| 1.5 s | 8 | 6 | 1.90 mm | 1.170 s |

![First in-position times and encoder rebounds by hold duration](hold.png)

Each cycle commanded a 64 mm raise and a 52 mm lower, both at a requested 0.6 s duration. Short and long holds followed the order S L L S L S S L, repeated twice. Every controller return succeeded. The 0.1 or 1.5 s delay started at the SDK return from the raise; the next raise followed the lower return by 0.5 s. No load was placed on the fork. Recovery is the rise from the reported minimum through the first in-position packet after the flag clears. The smallest counted rebound was 0.35 mm. The overlapping outcomes are from a single unit and session.

The ZED recorded 1,278 stereo pairs, including 806 in the synchronized crop. The robot supplied 950 state packets, all reporting dock contact. The test commanded no wheel movement. Five packets reported a nonzero wheel speed. The lift was lowered during cleanup, and a separate preflight found the robot asleep and charging at 3.738 V.

The pre-existing stereo tracker corroborated six of the twelve encoder rebounds using more than 0.5 px rise in both eyes and minimum template correlation of 0.85. Tread landmark changes across the compared endpoints stayed below 0.19 px. Trial 16 is an important disagreement: both tracked patches moved downward between the camera frames nearest the encoder minimum and ready flag, even though the encoder recovered 3.11 mm. The capture pairs pod and camera receipt clocks and does not establish exposure-level synchronization. The remaining encoder rebounds should not be counted as independently confirmed by stereo.

[Robot-only stereo video](lift.mp4) · [Camera frame times](camera.csv) · [SDK states and commands](sdk.csv) · [All 16 optical traces](recovery.png) · [Per-trial outcomes](summary.csv) · [Optical measurements](motion.csv)

Run analyze.py followed by groups.py in this directory. The full-resolution recording is retained on the ZED host under ~/vector-zed-nov27/hold-n29/lift.

The [driver timestamp reanalysis](clock.md) resolves the trial 16 direction disagreement described above and also corroborates trial 9.
