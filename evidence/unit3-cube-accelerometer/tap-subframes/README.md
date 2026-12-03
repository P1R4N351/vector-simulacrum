# Can the transmitted cube acceleration reproduce the hardware tap counter?

Across 18 physical recordings, 24,976 scored packets carried 36 hardware counter increments. We fed their retained Z words to the browser simulator's existing CubeSensor.store detector. Each nominal 10 ms slot reports a single word, while the detector sees nominal 2 ms chip frames. Two fixed assumptions for the four missing words were tested across every recording without fitting parameters. The hold case changes Z only on the fifth frame. The linear case distributes the change evenly between the retained words. The first ten packets of each run are excluded to let the initial debounce expire.

| Reconstruction | Predicted increments | Same-packet matches | Matches within one packet | Recall within one packet | Precision within one packet |
|---|---:|---:|---:|---:|---:|
| Hold | 23 | 10 | 19 | 53% | 83% |
| Linear | 5 | 1 | 2 | 6% | 40% |

Matches are one-to-one in packet order and account for unsigned byte rollover. The one-packet tolerance is in received sequence order, so during delivery gaps it has no fixed wall-clock duration. Neither method reconstructs missing packets. Both predicted zero increments in every run with zero observed increments. Even within runs with taps, total counts can hide timing errors: R5 had six observed and eight hold predictions, but only one exact match.

![Physical and reconstructed tap increments by recording](counts.png)

These results bound what these two replay assumptions achieved. They do not establish a ceiling for reconstruction, a fault in the detector, or an estimate of physical collision force. Transmitted accelerometer slots and independently reported counter bytes should remain separate validation targets. Interpolating packet words into smooth chip frames discards most of the tap evidence in these recordings. Validating impact physics requires comparing model-generated chip-frame output to both targets.

Run `python score.py` with Node, NumPy, and Matplotlib available in the checkout. The script uses the tracked physical cube.csv.gz files and invokes the canonical JavaScript detector. [Per-run scores](scores.csv).
