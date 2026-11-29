## Held-out replay of docked accelerometer noise

A third passive 45-second recording of the shelf Vector 2.0 returned 751 SDK reports. All reported charger contact and zero wheel speeds. The model and replay seeds were fixed before inspecting D. D has higher fresh-sample acceleration scatter on all three axes than training run A. In D the X standard deviation is 1.517 mg, Y is 1.192 mg and Z is 1.226 mg.

The experiment scaled the existing 1.26 mg noise amplitude by [1.054, 0.792, 0.835] while calm and on charger contact, before quantization. These are the run A fresh-sample standard deviations divided by 1.26. Each pair uses identical physics, recorded receipt times, initial joint positions and random seed. The score is the mean absolute difference between the three observed and simulated standard deviations after removing consecutive duplicate acceleration vectors and dropping the first 12 fresh samples.

| Held-out recording | Common amplitude MAE (mg) | Per-axis MAE (mg) |
|---|---:|---:|
| B, second recording | 0.131 | 0.088 |
| C, earlier recording | 0.132 | 0.078 |
| D, prospective repeat | 0.111 | 0.154 |

X was the most variable physical axis on every trial. The absolute amplitudes from A transferred poorly to D, particularly on Y and Z. One simulation seed per trial also leaves finite-sample uncertainty. The candidate remains experimental. These recordings characterize a single docked robot.

[Physical D](physical-d.csv) · [Overlay](calm-replay.png) · [Per-axis results](calm-replay-scores.csv)

### Reproduction

From a disposable checkout of this revision with the web dependencies installed, run the following. The patch instruments the canonical simulator. Both modes use that same build.

```sh
dir=evidence/v2-docked-imu-n29
gzip -dc "$dir/calm-axis-trial.patch.gz" | git apply -
python3 web/tools/export_model.py --no-robot
cd "$dir"
for spec in 'physical-b.csv b 43' '../docked-idle-imu/unit-C.csv c 44' 'physical-d.csv d 45'; do
  set -- $spec
  for mode in common axis; do
    node replay-transfer.mjs "$1" "/tmp/calm-$2-$mode.csv" "$3" "$mode"
  done
done
python3 score-calm.py /tmp
```
