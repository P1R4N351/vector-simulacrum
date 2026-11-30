# Does the cube inherit vertical wrist speed?

![Recorded lift and pitch projected into wrist travel](wrist.png)

We reconstructed the wrist path over the last resolved lift descent before the low-force packet arrived. We used the Vector 2.0 arm length and pivot geometry from the canonical model, the recorded SDK lift height and chassis pitch, and two hypothetical stationary pivots at nominal axle height. Neither axle was independently tracked. Translating or slipping supports can change the answer, and the wrist and cube can separate. These are interval-average wrist velocities inferred on the host receipt clock.

| Release | Encoder descent | Wrist vertical, fixed front axle | Wrist vertical, fixed rear axle |
|---|---:|---:|---:|
| Shelf wheelstand | −38 mm/s | −6 mm/s | +106 mm/s |
| Pickup set-down | −591 mm/s | −612 mm/s | −657 mm/s |

In the web simulator we copied just the vertical component to the free cube, keeping the camera-constrained baseline horizontal velocity, orientation, angular rate, 3 mm initial clearance and six acquisition phases. The zero-speed replays reproduced both archived packet streams byte for byte.

On the shelf the rear-axle assumption reproduced the low-force pair at four phases versus two for zero speed. At the same 10 ms phase it reduced impact RMS from 1.615 to 1.567 g. At 15 ms it increased it from 2.172 to 2.437 g. The effect depends on acquisition phase. Copying either reconstructed set-down speed missed the pair at every phase. The physical cube therefore cannot be replayed reliably by passing the last wrist descent straight through to the cube under these release conditions. Contact, fork deceleration after the measured interval, and clearance at separation remain unresolved. Timing is especially uncertain in pickup because the packet delivery gap spans the descent.

[Wrist estimates](wrist.csv) · [All 36 simulated outcomes](wrist-replay.csv) · [Original release and timing analysis](README.md). Run wrist.py then wrist_replay.py in this directory with the web dependencies installed.
