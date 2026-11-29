# Can wheel acceleration explain the cube signal during straight reverses?

On the two held-out reverse moves, using fore–aft acceleration estimated from the wheels reduced the cube direction error from 0.661° to 0.611°. It helped on both moves. Adding SDK pitch increased the combined error to 0.787°. This is a small effect on one grip.

![Measured deflection and pitch, acceleration and combined predictions](accel-transfer.png)

| Prediction, 120 ms velocity difference | Reverse 3 MAE | Reverse 4 MAE | Packet-weighted MAE |
|---|---:|---:|---:|
| Constant pre-move direction | 0.698° | 0.626° | 0.661° |
| SDK pitch | 0.779° | 0.880° | 0.831° |
| Wheel-derived acceleration | 0.644° | 0.581° | 0.611° |
| Acceleration and pitch | 0.717° | 0.853° | 0.787° |

The linear acceleration estimate is the difference in mean left/right wheel speed across a centered time window divided by the window duration. We convert mm/s² to units of gravity and add it along a fixed longitudinal direction perpendicular to the pre-move gravity vector. The combined prediction adds the horizontal component of the SDK pitch change and rotates the vertical component accordingly. The approximation ignores wheel slip, roll, and rotational acceleration at the cube chip. Centered differencing is an offline diagnostic.

Each model used the same reference window, packet deduplication, receipt clock and eight-packet vector averaging as the [pitch comparison](pitch-transfer.md). Mounting azimuth, and relative pitch polarity for the combined model, were chosen on the first two moves by minimum squared angular error. No amplitude gain or clock lag was fitted. Reverses 3 and 4 supplied the 70 held-out packets. The plot shows deflection from the reference direction; errors compare the full directions.

Changing the differentiation interval to 60 or 240 ms yielded held-out acceleration-only errors of 0.622° and 0.610°. This narrow check supports a modest longitudinal signal. The four reverses come from one pickup, and the encoder estimate is not an independent chassis acceleration measurement. These results do not establish a cube contact parameter.

[All per-move scores and sensitivity runs](accel-transfer.csv) · [Reproduce](accel_transfer.py) · [Physical footage](carry.mp4)
