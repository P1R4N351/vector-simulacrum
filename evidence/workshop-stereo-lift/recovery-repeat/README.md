# Independent repeat of six docked fork lowers on the workshop Vector

On November 29 the workshop ZED 2 recorded 562 stereo pairs during six cycles. Each cycle raised the fork to 64 mm and lowered it to 52 mm with a requested 0.6 s duration per move. All 392 SDK states reported dock contact. The wheels received no drive commands. Four packets reported −1 mm/s on the left wheel. The robot finished with the fork lowered and a separate preflight confirmed asleep, docked and charging at 3.738 V.

| Lower | First in-position (s) | Encoder rise from minimum (mm) | Left / right rise (px) | Minimum endpoint correlation |
|---|---:|---:|---:|---:|
| 1 | 1.338 | 2.76 | 4.59 / 7.23 | 0.826 |
| 2 | 1.398 | 2.41 | 5.30 / 5.36 | 0.955 |
| 3 | 0.860 | 0.00 | −1.15 / −1.89 | 0.776 |
| 4 | 0.856 | 0.00 | 0 / 0 | 0.984 |
| 5 | 1.336 | 1.38 | 3.60 / 4.46 | 0.924 |
| 6 | 0.919 | 0.00 | 0 / 0 | 0.992 |

Three lowers undershot and rose again before the in-position flag. The other three reached the flag sooner with zero sampled encoder recovery. The November 27 session saw five rebounds in six trials. The same tracker confirms reversal in both images on trials 2 and 5 here. Trial 1 agrees in direction but falls below the 0.85 image correlation threshold. Trial 3 also falls below threshold. On trials 4 and 6 the two timing landmarks select the same camera frame, so the image pair cannot resolve motion within that interval. Tread control motion was under 0.11 px across all endpoint pairs. The different outcomes at identical command settings supply a repeatability target for the simulator. Neither session establishes the underlying control mechanism.

![Optical fork motion for each lower, with encoder trough and in-position markers](recovery.png)

[Robot-only stereo video](lift.mp4) · [Camera receipt times](camera.csv) · [SDK states and commands](sdk.csv) · [Trial measurements](summary.csv) · [Optical samples](motion.csv) · [Original six trials and analysis script](../recovery/README.md)

The published crop contains 330 stereo pairs. Times are relative to the first command using camera-host and pod receipt clocks. Exact exposure-to-encoder synchronization was not measured. Reproduce the plot and tables by running ../recovery/analyze.py with this directory as the working directory. Raw stereo pairs remain on the capture host in ~/vector-zed-nov27/repeat-n29/lift.
