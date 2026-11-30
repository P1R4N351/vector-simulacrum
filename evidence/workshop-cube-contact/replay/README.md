# Free cube replay of the workshop roll

The canonical first-generation free-cube scene misses the quarter-turn. In MuJoCo 4.0.1, replaying measured chassis odometry and lift and head encoders gives 2.9° final cube rotation and 8.0 mm horizontal displacement, compared with 91.0° and 26.1 mm from the last pre-command marker pose to the last observed pose in the physical roll. The previous physical report used the first observation *inside* the command as its reference, giving 90.5° and 26.0 mm.

Moving the initial cube 2 mm closer or farther along Vector's forward axis gives 2.4° or 2.8° of final rotation. In another replay, integrating the lateral head gyro and adding the change in head encoder angle estimates the chassis pitch relative to its starting angle. Assuming the front rises about the rear ground point gives 2.0° and 11.4 mm. None of the four trajectories exceeds 10° of rotation during the roll. The missing quarter-turn is larger than the effects of the tested initial offsets and pitch approximation.

## Boundary conditions

The cube starts from the observed position and quaternion, settles for 250 ms, then moves freely under contact. The locked input is the robot's measured trajectory interpolated to the 1 ms solver tick. The level case uses the SDK horizontal pose in the model's front-axle reference frame. Robot chassis and head, lift and wrist joint positions and velocities are imposed each tick; the simulator advances contact and all cube degrees of freedom. The adjacent workshop objects and desk material were not surveyed. The unpowered cube's mass and center of mass are unmeasured; this baseline uses the production scene inertia. Odometry can slip at contact and the SDK timestamps are host receipt times. There is no independent view of which tooth contacted which edge. The diagnostic establishes a failure for these replay conditions; it does not isolate an erroneous friction coefficient or justify refitting one from this attempt.

From the repository root with MuJoCo 4.0.1, NumPy and Matplotlib installed:

```sh
PYTHONPATH=. python evidence/workshop-cube-contact/replay/replay.py web/public/robot/vector-free.xml evidence/workshop-cube-contact/trace.csv
```

The last digit of each CSV filename is 1 for the gyro pitch sensitivity and 0 for the level runs. Each line gives time, net rotation, and horizontal distance from the settled start. The plot shows measurements only at actual marker observation times.
