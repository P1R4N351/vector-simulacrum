# Can a fixed change of cube sensor axes recover the impact?

**The replay is missing impact magnitude even if the sensor axes can rotate freely.** Across all tested sites and qualifying phases, the largest vector at the recorded shelf peak slot was **1.014 g** against **3.825 g** measured. On pickup the largest simulated vector at the recorded peak slot was **2.581 g** against **4.020 g** measured. Rotating a vector preserves its magnitude.

![Physical and simulated signed acceleration at three impact slots](axes.png)

We used the [camera-constrained release replays](../README.md), requiring both near-zero samples in the physical packet slots. For each of the 54 qualifying site/phase pairs per recording, we fitted one proper rotation to the following three XYZ vectors by least squares (no scaling, reflection, translation or time shift). We also calculated a lower bound by allowing a different rotation at every sample, leaving only differences in magnitude. All errors below are RMS over nine signed components.

| Three impact samples | Shelf | Pickup |
|---|---:|---:|
| Center sensor, original axes | 1.615 g | 1.297 g |
| Center sensor, shelf-selected rotation | 1.316 g | 1.154 g |
| Optimistic minimum, separately fitting site, phase and rotation for each recording | 1.210 g | 0.949 g |
| Lower bound, separately optimizing site and phase and ignoring direction | 1.122 g | 0.917 g |

The center-sensor fit chose a 110.4° rotation at 10 ms on the shelf. The pickup column uses the native centered replay’s best qualifying phase (0 ms); the shelf phase missed the pickup low-force pair. Applying the same fitted rotation to the previously measured gravity directions would move them by 30.9° on the shelf and 70.6° on pickup. This rules out adopting that output rotation as a mounting calibration.

On pickup, the measured acceleration changed direction by 168.6° and then 143.2° between adjacent impact samples. In the centered replay at 0 ms it turned by 3.7° and then 45.9°. Any fixed axis rotation preserves these angles. This compares relative directions in the retained samples, including a low-amplitude middle sample. These tests concern a post-readout coordinate change for a fixed trajectory. Changing the cube’s yaw relative to its incoming horizontal velocity would change contact mechanics and requires a different replay.

[Per-case errors and inter-sample angles](scores.csv) · [Scoring and plot](compare.py). Run compare.py in this directory with NumPy and Matplotlib. It reads the archived simulated packets, physical recordings and gravity references.
