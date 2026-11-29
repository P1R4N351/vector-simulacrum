# Can reflected lift inertia explain the rebound?

We varied the MuJoCo lift hinge armature across 0, 1, 4, 16, 64 and 256 times the canonical 5 × 10⁻⁶ kg·m². Each replay starts docked and applies the physical command sequence. All other physics and controller parameters are shared. The canonical replay reproduced the archived simulated height and status packets exactly.

The two earlier sessions contain 24 unloaded commands, alternating 64 mm raises and 52 mm lowers. For each command we scored height RMSE at the physical SDK packet times from command issue through physical action return, then weighted moves equally. The lowest calibration error occurred at ×16 (1.8331 mm versus 1.8336 mm at ×1). The ×256 setting increased it to 1.9296 mm. These factors probe sensitivity. They are not measured motor inertias.

![Calibration error and physical and simulated lower recoveries on the held-out session](inertia.png)

The [held-out session](../hold-crossover/README.md) has 16 raises and 16 lowers on the same robot, with short and long pauses before lowering. Recovery is the height gained from the minimum through the first in-position packet after the flag clears. See the [driver-clock comparison](../hold-crossover/clock.md) for independent stereo evidence. Results apply to an unloaded docked lift.

On held-out lowers, the measured median recovery was 2.07 mm and the maximum was 3.45 mm. Both simulations gave exactly zero on every lower. Increasing armature from ×1 to ×16 moved lower trajectory RMSE from 1.90379 to 1.90365 mm, while raise error increased from 1.296 to 1.315 mm. Mean absolute ready-time error stayed at 0.312 s on lowers and 0.012 s on raises. All replayed actions completed. We retain the canonical setting. This test rules out the selected inertia adjustment as a sufficient explanation for the missing rebound.

[Per-command scores](scores.csv) · [Replay sweep](study.py) · [Plot](plot.py). Run study.py from a checkout with the canonical web dependencies installed, then run plot.py with Matplotlib.
