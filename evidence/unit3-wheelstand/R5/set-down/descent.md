# Where was the cube as the fork slowed?

![Registered SDK lift and cube corner, with image-plane path](descent.png)

We checked whether a single progress variable could describe both the fork descent and the cube corner in the physical pickup set-down. The encoder travels from 90.31 to 28.62 mm. For each of two color thresholds with coverage across the landing, the red corner's centroid is projected onto the straight line joining its median position in frames 344–348 to its median in frames 354–357. Percentages describe each channel relative to its own endpoints. The perpendicular residual retains the part of the camera motion lost in a one-dimensional comparison.

| Frame | Time (s) | Cube progress | Interpolated lift progress | Corner perpendicular displacement |
|---|---:|---:|---:|---:|
| 349 | 39.776 | 1.6–2.1% | 5.5% | within 0.5 px |
| 351, blurred | 39.896 | 92.4–92.9% | 62.8% | −4.4 to −4.0 px |
| 352, visible gap | 39.936 | 101.0–101.8% | 101.1% | +6.4 to +6.9 px |
| 354 | 40.096 | 100.0–100.9% | 100% | within 0.1 px |

The corner had covered most of its projected travel while the encoder was still descending on the registered timeline. Frame 350 has no usable centroid. Frame 351 is blurred, and shifting the encoder trace by about 31 ms would bring its interpolated progress into agreement with that single frame. The data cannot identify a lead of the cube over the fork in physical time. Exposure, SDK latency, perspective, rotation and the indicator centroid all affect that comparison.

The shape constraint survives a constant clock offset: between frames 351 and 352 the corner crosses the endpoint line, swinging about 10–11 px perpendicular to it at both thresholds. By frame 354 it has returned to within 0.1 px. The existing fork-opening and shelf-fastener controls remain at their frame-352 positions through this interval *after frame 352*. This shows settling after the first visible gap. It does not establish floor contact or settling before the rapid fork descent. A coupled replay can be scored against this two-dimensional reversal at the same viewpoint even if BLE delivery latency remains unresolved.

[Frame measurements](descent.csv) · [Source frames and registration limits](README.md) · [Border rotation check](rocking.md). Run descent.py in this directory with NumPy and Matplotlib.
