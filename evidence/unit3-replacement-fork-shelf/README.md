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

## Stationary cube before the trial

The independent pretrial recording contains 177 acceleration packets (531 three-axis samples) over 6.29 s of receiver time. Measured within-packet noise on X/Y/Z was 2.39/2.86/3.48 mg. The frozen simulator produced medians of 1.99/2.33/2.68 mg across 64 seeds with the same packet count. All three measurements exceeded the corresponding central 95% simulation interval. Each comparison uses RMS successive slot differences divided by √2, so interrupted Bluetooth reception between packets does not create false acceleration steps.

Noise varied within the recording. For three consecutive 59-packet blocks, Z measured 2.59, 2.60 and 4.79 mg. Even after omitting the single packet with the largest XYZ step, the full-record Z estimate was 3.18 mg. The original 643-packet reference recording measured 2.68 mg on Z. A permanent increase in simulated chip noise would worsen agreement with that reference. These measurements cannot distinguish shelf vibration, small cube motion, or a change in sensor noise.

![Stationary cube noise by axis](cube-rest-comparison.png)
![Time variation in stationary cube noise](cube-rest-timeline.png)

Run `uv run --with matplotlib python cube_rest_check.py` from this directory. The replay uses the canonical chip and packet model with the earlier reference pose. The held-out recording supplies the comparison and packet count.
