# Cube orientation changes after visible fork separation

In the R5 pickup set-down clip, both horizontal borders of the **upper-face glyph** change their projected angles after shelf becomes visible between the fork and cube. From the first separated frame (352) to frame 354, 160 ms later, the upper border turns **7.0°** and the lower border **8.0°** in the image. Across nine settings per border, the paired changes span **7.0–10.5°** and **7.0–8.5°** respectively. Positive means clockwise in this rectified view.

![Cube crops with the fitted edges in orange, and both edge-angle traces](rock.png)

The lower border already shows a 7.0–9.5° change at frame 353, 80 ms after the first visible gap. The upper border on that blurred frame is sensitive to the fit (−0.5 to +10.0° change). Both borders have much more consistent fits by frame 354. The result supports a visible change of orientation after separation. The single projection cannot isolate roll, pitch and yaw, and translation of an inclined face can also change its apparent angle. The two-frame interval cannot resolve the peak angular speed, bounce count or exact time of rest.

For each manually localized border, the fitter maximizes mean intensity contrast across straight candidate lines. Green and red channels respectively reduce contamination from the adjacent red and cyan lights. The displayed fit uses a 12 px half-span and samples 1.5 px either side. The sensitivity check pairs identical settings across frames for three half-spans (10, 12 and 14 px) and three contrast radii (1, 1.5 and 2 px). The range is measurement sensitivity, not a statistical confidence interval. Angles are quantized at 0.25°. Times use the same camera PTS registration as the [gap measurement](README.md).

A physical replay can be checked against this observable by projecting the same marker from the recorded viewpoint and comparing its change in angle over the first 160 ms of visible separation. The 7–10° target applies to that projected marker only. No simulation constants were fitted from these frames.

[Per-frame fits at all settings](rock.csv) · [Reproduction script](rock.py) · [Full recording](../carry.mp4). Run python rock.py alongside set_down.py with its existing dependencies.
