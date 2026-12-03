# Inventory of recorded cube low-force/impact events

We screened 117,264 received XYZ samples across 29 nonempty recording or trial streams in the archived wheelstand, physical repeats, spin-cube, accelerometer and docked grip/lights tables listed in [runs.csv](runs.csv). The unit of search is a contiguous run of received slots below 0.05 g followed by a peak above 1.5 g within the next three received slots. Each axis is converted at 8192 counts/g. No interpolation, timing estimate or contact label enters the search.

Only two events had at least two consecutive low slots: the existing R5 pickup set-down (three, then 4.02 g) and S22B shelf release (two, then 3.83 g). At 0.10 g the result is identical. This archive screen provides no third independent event for the previously used two-slot test. It does not rule out shorter releases, lost samples or unrecorded contacts.

W8 has one 0.038 g slot, followed by two samples between 0.10 and 0.20 g, then a 3.065 g peak. Its low-force packet arrived 1.485 s after the start of the physical pop_a_wheelie action, inside a wheelstand attempt. The cube counter held at 31 across these packets. The action log does not establish that the fork released the cube here. Relaxing the low cutoff to 0.20 g admits this event and a second event in S22B. Using W8 as a free-release holdout would confound both the cutoff and the mechanism.

![Screened impact events](events.png)

Run python screen.py in the simulator checkout with NumPy and Matplotlib. [Event slots](events.csv) · [Sensitivity to the low-force cutoff](sensitivity.csv) · [W8 action log](../../unit3-wheelstand/W8/actions.csv).

## Wheelstand W8 versus W4

The largest cube acceleration came during different motions on the two runs. We aligned cube packet and SDK state receipts to the recorded pop_a_wheelie dispatch, retaining bracketing SDK samples rather than inferring a precise contact instant. The comparison covers the common robot/cube recording interval in the first 4.6 s of each action.

| Run | Peak | Receipt after command | Lift on bracketing reports | Left/right wheels on bracketing reports |
|---|---:|---:|---:|---|
| W8 | 3.065 g | 1.527 s | 39.9 → 53.0 mm | 0/0 → 0/0 mm/s |
| W4 | 4.502 g | 4.040 s | 90.6 → 66.8 mm | 100/93 → 128/115 mm/s |

In W8 the robot remained nearly level on the reports surrounding the peak. An additional 2.359 g peak arrived during lowering at 3.629 s. The early W8 peak therefore provides a separate validation target for the rising fork with stationary wheels. The data cannot resolve the exact fork–cube contact. In W4 the largest packet straddled the rapid transition out of the elevated lift pose. The existing late-window contact replay uses a narrower scoring window and should be compared to peaks from that same interval.

![Lift, cube acceleration, tracked wheels and chassis pitch](wheelstand.png)

Gray marks the observed elevated interval from the first lift report at or above 80 mm through the last report before descent below 75 mm. The orange line marks the largest cube packet magnitude. Points are shown at receipt time; multiple cube samples can share one timestamp. [Per-phase maxima and bracketing gyro](wheelstand.csv). Run python wheelstand.py.

## Did the W8 jolt leave the cube tilted?

After the 3.065 g packet the measured specific-force direction returned close to its pre-rise direction. During 1.8–2.2 s the fork was 80.2–93.5 mm high, all reported wheel speeds were zero, and the W8 cube's median vector was only 0.13° from its 0.8–1.25 s baseline. The 90th percentile angular scatter of packet means around the post-rise median was 0.15° (six packets). In W4 the corresponding change was 0.03° with 0.17° scatter (12 packets). Median-vector magnitudes stayed near 0.97 g on both runs. At 2.3–2.7 s W8 was still within 0.08° of baseline. The subsequent 2.7–3.0 s window had 8.36° scatter despite a similarly close median; the cube was less steady then.

[Independent camera tracking](../../unit3-wheelstand/reproduction/early-cube-track.md) found visible W8 corner movement during the rise with stable background references. Together the measurements support a brief disturbance with recovery of the gravity direction. An early-contact replay should reproduce both the transient and the quiet raised-fork interval. The accelerometer cannot resolve yaw about gravity, net translation, or whether the fork was still touching the cube.

![Cube force direction, magnitude and fork height](attitude.png)

Vectors are averaged over three slots per received packet, then summarized by the componentwise median within each window. Directional scatter is descriptive, not an angle calibration or confidence interval. [Packet counts, XYZ medians, and wheel/encoder checks](attitude.csv). Run python attitude.py.
