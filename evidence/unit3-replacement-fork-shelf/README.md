# Unit 3 replacement fork and interrupted pickup

On December 2 a native square-pickup attempt ended with Unit 3 falling from the shelf. The operator witnessed the fall. The runner waited synchronously for pickup completion and only checked its guard conditions between commands. It missed a sustained cliff indication during approach. Motor stop was subsequently confirmed. Unit 3 was later verified charging with quiet mode active.

Times below use SDK message receipt relative to issuing pickup. The last clear packet arrived at +4.595 s. At +4.698 s the cliff flag was on, the two reported wheel speeds were 79 and 72 mm/s, and pitch was −0.2°. At +5.356 s pitch reached −12.4° and the wheels reported 0 and 10 mm/s. The picked-up flag first appeared at +5.589 s and the falling flag at +5.807 s. These observations establish warning order. Braking distance and remaining physical clearance at first warning are unknown.

![Pitch, speeds, and status](fall-trace.png)

![Side cameras at the cliff, tip and fall samples](side-frames.jpg)

The lower camera row captures the edge event. Camera frames were selected by capture-host monotonic-to-wall clock conversion and nearest SDK receipt time. The two hosts have no measured synchronization error bound. The robot leaves the camera view before impact.

![Replacement fork in profile](fork-detail.jpg)

The installed hook tips point forward. Rotating the registered fork mesh 180° about the wrist in the simulated fixture produced 10 successful pickups in 15 square trials, compared with 0 in 15 before rotation. All five lateral offsets succeeded at each of 7 and 11 mm commanded overtravel and all failed at 3 mm. Wrist translation still needs independent measurement. The physical attempt did not complete a pickup and cannot validate that success rate.

![Simulated pickup responses](square-fork.png)

![Recorded lift and cube acceleration during the interrupted attempt](interrupted-trial.png)

## Falling flag replay

Given the recorded aggregate cliff bit and head acceleration, the canonical Vector 2 detector produces one falling interval. Across five 1 ms offsets of the 5 ms control clock, holding each SDK sample predicts onset at 5.740–5.744 s and release at 5.955–5.959 s. Linear interpolation of the three acceleration components gives 5.734–5.738 s and 5.908–5.912 s. The last observed clear packet was at 5.772 s and the first asserted one at 5.807 s. The last asserted packet was at 5.954 s and the next clear one at 6.026 s.

Both reconstructions assert before the last clear observation. Release agrees with the observed interval only under sample hold. Checking clock phase alone cannot reconcile onset. SDK receipts do not expose native acceleration between packets, filter state or individual cliff ranges, so this replay tests the falling rule conditional on its inputs. It cannot measure cliff detection accuracy or isolate firmware latency. All thresholds are frozen.

![Measured head acceleration and falling flag against canonical replay](fall-sensor-replay.png)

Run from this directory with the repository on PYTHONPATH using `PYTHONPATH=../.. uv run --with matplotlib python replay_fall_sensor.py`. The input CSV contains relative times and physical measurements.
