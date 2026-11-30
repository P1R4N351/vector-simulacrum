# Can one release time predict both red corner motion and marker rotation?

We compared ten archived angular starts at four marker correspondences and 33 release offsets (0–160 ms in 5 ms steps). The camera uses the settled two-face registration. For each trial, the LED and both marker borders share one simulated trajectory and clock. Frames 354–357 anchor the terminal LED ray. Frame 352 is the first visible gap, and frame 353 follows 80 ms later. The threshold and 0–4 mm emitter-depth sensitivity follows the [previous landmark test](descent.md).

Only three spin, correspondence and time combinations satisfy the three recorded glyph bounds. We reproduced the complete nominal [two-face match list](projection/two-face.md) before scoring the LED. Among those three cases, even the smallest first-gap LED error is **7.99 px**. That exceeds the earlier settled registration's largest leave-one-landmark-out error (2.54 px). The latter measures static registration only.

| Start | Offset matching glyph | Frame 352 LED error | Offset minimizing frame 352 LED error¹ | Minimum error | Predicted lower-border rotation by frame 353 at LED optimum |
|---|---:|---:|---:|---:|---:|
| −4 rad/s X | 20 ms | 10.0–16.9 px | 0 ms | 3.48 px | 6.64° |
| +2 rad/s Y | 135 ms | 8.0–10.5 px | 145 ms | 3.25 px | 4.17° |
| +4 rad/s Y | 100 ms | 8.8–11.3 px | 115 ms | 2.98 px | 3.04° |

¹ Retains spin and correspondence and allows the most favorable tested threshold and emitter depth. Frame 352 supplies the LED fit. The measured lower border rotated 7.0–9.5° by frame 353. At the +2 Y LED optimum, the predicted upper and lower changes by frame 354 are 4.41° and 4.17°, also short of the measured 7.0–10.5° and 7.0–8.5°. A later clock can bring the simulated corner closer while moving the simulated glyph farther from the measured rotation. This result applies to the sampled release conditions. It does not identify a unique missing contact force.

![LED pixel error versus shared release offset](corner-timing.png)

[All joint scores](corner-timing.csv.gz). Run corner_timing.py with NumPy, SciPy, OpenCV and Matplotlib.
