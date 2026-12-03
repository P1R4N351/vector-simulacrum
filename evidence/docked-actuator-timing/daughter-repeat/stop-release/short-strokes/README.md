# Short lift lowers on the workshop charger

Twelve archived 44 → 32 mm lowers, six at each requested duration, were replayed at the recorded command times with the same initial conditions and random seed. The experimental controller preserves accumulated holding power until the delayed servo command changes. There was no parameter fit. This is one physical robot and one direction.

![Lift traces and paired model differences](overlay.png)

| Requested duration | Mean absolute onset error at 0.15 mm, frozen → delayed | At 2 mm | At 6 mm | Mean per-trial height RMSE, frozen → delayed |
|---|---:|---:|---:|---:|
| 132 ms | 88 → 20 ms | 20 → 20 ms | 10 → 10 ms | 1.58 → 1.61 mm |
| 600 ms | 245 → 182 ms | 104 → 104 ms | 43 → 43 ms | 1.54 → 1.61 mm |

Onset is the first of two consecutive SDK samples past threshold relative to that trace’s median pre-command height. The differences are resolved only at packet cadence. RMSE uses absolute height from command through 1.05 s. The candidate helps detect the smallest motion but slightly worsens height error in both groups. The canonical servo stays unchanged. Interrupted moves remain untested.

From evidence/workshop-joints-20261127/lift-duration with the web test dependencies installed:

```sh
work=$(mktemp -d)
mkdir "$work/0" "$work/1"
for variant in 0 1; do
  VECTOR_REPLAY_OUTPUT="$work/$variant/" VECTOR_REPLAY_DELAYED_RESET="$variant" node replay.mjs short-repeat/
done
MPLBACKEND=Agg python ../../docked-actuator-timing/daughter-repeat/stop-release/short-strokes/compare.py "$work/0" "$work/1"
```

## Where the slow stroke diverges

The 41 → 38 mm band takes longer in the canonical model in both sessions. For the 600 ms request, median paired excess time was 84 ms in the original two strokes and 85 ms in the six repeat strokes. Median **physical** times in that band were 48 and 45 ms, respectively, compared with 133 and 140 ms simulated. Measuring elapsed time between two encoder heights removes any constant command or telemetry delay. In the same band the fast requests gave just 3 and 4 ms median excess. This points to the slow command's motion profile or encoder response.

![Time in two lift height bands with SDK sample brackets](segments.png)

The 38 → 35 mm section was less repeatable. Median excess time for the slow request changed from −21 ms to +83 ms between sessions. Each dot uses linear interpolation between SDK packets. The bars bound error using the bracketing sample times alone. For slow 41 → 38 mm traversals, three of eight bounds excluded zero. Multiple crossings can occur inside a single packet interval, so these measurements do not resolve instantaneous motor speed. No new model parameters were fitted.

To reproduce, run the frozen replay on the original recording as well as the short-repeat session above, then pass those two output directories in order:

```sh
mkdir "$work/original"
VECTOR_REPLAY_OUTPUT="$work/original/" node replay.mjs ./
MPLBACKEND=Agg python ../../docked-actuator-timing/daughter-repeat/stop-release/short-strokes/segments.py "$work/original" "$work/0"
```
