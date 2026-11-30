# Workshop free-cube roll under motor control

The frozen first-generation model rolls the cube onto the observed face when its chassis and linkage respond to contact. The measured wheel speeds and encoder angles serve as proxy targets for the tread, lift and head controllers. The solver advances the robot and cube together. The previous replay that prescribed the robot's positions ended at 2.9°. This experiment changes the input boundary condition and retains the public scene geometry, controller parameters and cube materials.

| Quantity | Workshop observation | Motor-driven replay |
| --- | ---: | ---: |
| Net cube rotation | 91.0° | 90.0° |
| Horizontal cube displacement | 26.1 mm | 37.2 mm |
| Peak chassis excursion from starting position | 56.0 mm (SDK odometry) | 47.4 mm |
| Final orientation separation from marker estimate | — | 2.47° |

The replay overshoots cube travel by 11.2 mm (43%). The displacement vectors differ by 11.4 mm. All four ±2 mm fore/aft or lateral perturbations finish on the same face. Their displacement-vector errors range from 9.6 to 11.1 mm. These are sensitivities of one recorded trial.

The first loaded tread–cube contact sampled at the 5 ms control cadence is at 2.530 s. Before it, the horizontal separation between simulated chassis position and physical odometry already reaches 15.3 mm. At 2.0 s, both simulated conditions have moved 13.5 mm while physical odometry gives 25.8 mm. Whole-run lift RMSE is 2.22 mm with the cube and 2.03 mm on the clear table. The approach discrepancy makes the endpoint insufficient to identify a change in cube friction.

The simulated crossbar loads at 3.135 s. Cube rotation passes 45° at 4.200 s and 85° at 4.510 s. The physical marker is occluded around the overturn, so these intermediate times remain predictions. The largest sampled pair overlap is 0.42 mm. Recorded contact loads are samples at control ticks and can miss substep peaks.

![Lift, chassis excursion, cube rotation and signed travel](motor-replay.png)

From the repository root with MuJoCo 4.0.1, NumPy and Matplotlib installed, run

```sh
PYTHONPATH=. python evidence/workshop-cube-contact/motor-replay/run.py evidence/workshop-cube-contact/trace.csv web/public/robot/vector-free.xml
```

Both runs use the same observed start heading and encoder profiles. The cube run settles its starting marker pose for 250 ms before the clock starts. The adjacent fixture stays in the scene for both runs. Chassis and lift traces use the simulator's published state, while cube poses use solver state. The SDK trace has host-receipt timestamps, sparse cube observations and wheel-derived chassis pose. The wheel command and motor PWM that produced the measured speeds were not recorded. This single workshop roll cannot establish fleet-wide accuracy.

![Physical and simulated wheel speeds](wheel-tracking.png)

At 2.0 s the time integral of mean wheel speed is 24.6 mm on the robot and 12.8 mm in simulation. This 11.8 mm difference accounts for most of the 12.3 mm chassis-excursion gap at that instant. The replay feeds measured wheel speeds through a second motor response; without the original drive command this cannot distinguish an incorrect motor model from an incorrect input. A tread friction change would confound the two.
