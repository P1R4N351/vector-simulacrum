# What supported the cube after sideways insertion?

We instrumented the [lateral seating replay](lateral-seat.md) to recover the signed world-vertical contact force on the free cube. We scored the 32 entries at each timestep that touched the fork during insertion and finished within 5° of the recorded gravity direction. Five degrees is a sensitivity cut. The cube's pose relative to the physical tooth remains unknown.

| After removing the guide | 1 ms step | 0.5 ms step |
|---|---:|---:|
| Median mean upward force, fraction of cube weight | 0.058 | 0.053 |
| Largest mean upward force among the 32 | 0.277 | 0.263 |
| Median cumulative time supported at ≥ half weight | 2.5 ms | 0.75 ms |
| Maximum cumulative time supported at ≥ half weight | 45 ms | 43.5 ms |
| Trials with simultaneous upward fork load on both sides | 1 / 32 | 1 / 32 |
| Longest cumulative bilateral load | 14 ms | 9 ms |

These means cover the whole interval from guide release to first shelf contact, including any free fall. The time-above-threshold metric counts the actual support episodes within that interval. Bilateral here means at least one fork contact on each side of the robot centerline delivering more than 1% of cube weight upward. It does not establish that either tooth was hooked.

![Post-release support broken down by contact surface](seat-load.png)

At 1 ms, equal-weight averaging of the 32 trial means gives 7.1% of cube weight from fork contact with the rigid shell and 2.5% from fork contact with the rubber. The corresponding values at 0.5 ms are 5.9% and 2.8%. Neither arm link contributed vertical impulse in this subset. At 1 ms the contact normals contributed 7.4% of weight and tangential contact forces 2.3% across materials. The force sum agrees with the observed change of simulated cube COM vertical momentum plus gravity to within 1e−12 cube weights in the selected trials at both steps.

The failure starts at load transfer: the inserted cube seldom receives even half its weight in upward force for a sustained interval, despite its initially plausible orientation. The physical recording establishes a hold of at least 350 ms but does not measure how that load was shared. These measurements describe the simulated grip and cannot determine the physical fork friction.

Run lateral_seat.py with --loads at both timesteps using the [printed fixture](coupled-hold.md), then run seat_load_plot.py. [1 ms contact breakdown](seat-load-1ms.csv) · [0.5 ms contact breakdown](seat-load-0.5ms.csv).
