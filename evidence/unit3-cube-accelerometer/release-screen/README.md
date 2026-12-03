# Inventory of recorded cube low-force/impact events

We screened 117,264 received XYZ samples across 29 nonempty recording or trial streams in the archived wheelstand, physical repeats, spin-cube, accelerometer and docked grip/lights tables listed in [runs.csv](runs.csv). The unit of search is a contiguous run of received slots below 0.05 g followed by a peak above 1.5 g within the next three received slots. Each axis is converted at 8192 counts/g. No interpolation, timing estimate or contact label enters the search.

Only two events had at least two consecutive low slots: the existing R5 pickup set-down (three, then 4.02 g) and S22B shelf release (two, then 3.83 g). At 0.10 g the result is identical. This archive screen provides no third independent event for the previously used two-slot test. It does not rule out shorter releases, lost samples or unrecorded contacts.

W8 has one 0.038 g slot, followed by two samples between 0.10 and 0.20 g, then a 3.065 g peak. Its low-force packet arrived 1.485 s after the start of the physical pop_a_wheelie action, inside a wheelstand attempt. The cube counter held at 31 across these packets. The action log does not establish that the fork released the cube here. Relaxing the low cutoff to 0.20 g admits this event and a second event in S22B. Using W8 as a free-release holdout would confound both the cutoff and the mechanism.

![Screened impact events](events.png)

Run python screen.py in the simulator checkout with NumPy and Matplotlib. [Event slots](events.csv) · [Sensitivity to the low-force cutoff](sensitivity.csv) · [W8 action log](../../unit3-wheelstand/W8/actions.csv).
