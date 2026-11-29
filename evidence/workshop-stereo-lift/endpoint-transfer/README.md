# Does a settled-height offset transfer to other lift profiles?

Adding 1.205 mm to the simulated endpoint made held-out lowers less accurate overall. Across 24 lowers from three separate physical recordings, mean absolute error rose from 0.76 to 1.25 mm. The offset was frozen at the median measured-minus-simulated error of 20 earlier calibration examples on the same unit (64→52 mm in a requested 0.45 s).

![Mean absolute endpoint error by protocol and direction](transfer.png)

| Held-out lower protocol | Commands | Canonical MAE | With offset |
|---|---:|---:|---:|
| 52 mm, 0.4 s | 4 | 1.12 mm | 0.95 mm |
| 52 mm, 0.8 s | 4 | 0.26 mm | 1.12 mm |
| 48 mm, 0.6 s | 4 | 0.95 mm | 1.81 mm |
| 56 mm, 0.6 s | 4 | 0.77 mm | 1.03 mm |
| 52 mm, 0.6 s, alternating preparation heights | 8 | 0.73 mm | 1.29 mm |

The 0.4 s group improved slightly. Each of the other four groups worsened. The same positive offset increased error on 23 preparation raises from 1.08 to 1.97 mm. Giving raises the opposite sign yielded 1.06 mm, a 0.03 mm improvement on this sample. These results provide little support for a constant sensor offset or a single direction-dependent correction.

Each score compares the physical and canonical SDK heights at the last physical packet in the 0.25 s following physical action return. All scored packets reported in-position. One of the 48 held-out moves (target crossover, raise 9) had no packet in that window and is excluded. The full command sequences were replayed on the canonical docked model, including commands outside the scoring set. All simulated actions completed. The correction was evaluated only at the endpoint, on one unloaded robot. We retained the canonical calibration.

[Per-command endpoint scores](scores.csv) · [Replay script](replay.py) · [Scoring and plot](score.py) · [Previous same-profile comparison](../target-boundary/start-height.md). Run replay.py followed by score.py in this directory.
