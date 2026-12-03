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
