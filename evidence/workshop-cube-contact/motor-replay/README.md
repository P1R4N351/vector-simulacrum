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

## Does the approach timing transfer to the retreat?

An offline input advance restores most of the missing approach speed. On the unloaded forward approach we compared the two reported wheel traces with the physical encoders over 1.15–2.25 s. Searching 0–250 ms in 5 ms steps gave 215 ms. Even the latest sample used in selection precedes the original 2.530 s simulated contact. We froze the advance, shifted only the wheel targets, and reran the loaded and unloaded simulations. The lift and head retained their original clock. This is an offline reconstruction using future encoder samples.

| Outcome | Original | Advanced |
| --- | ---: | ---: |
| Loaded approach individual-wheel RMSE (mm/s) | 16.89 | 4.58 |
| Held-out retreat individual-wheel RMSE (mm/s) | 16.80 | 13.98 |
| Held-out retreat chassis XY RMSE against odometry (mm) | 5.99 | 12.96 |
| Cube endpoint displacement-vector error (mm) | 11.42 | 9.16 |
| Cube endpoint orientation error (°) | 2.47 | 2.56 |

The retreat check covers 3.15–5.05 s of the same physical roll. The advanced replay moves 22.4 mm along world Y during the first 0.65 s of retreat, versus 16.1 mm measured. During braking and settling (4.50–5.05 s) it moves only 2.8 mm versus 14.8 mm measured. At 4.50 s its chassis is already 12.7 mm ahead of the physical odometry **with the cube removed**. Adding the cube increases that discrepancy by another 6.1 mm. Advancing the whole stroke moves braking too early and doubles retreat position RMSE. The frozen production timing is retained. Independent chassis tracking and the native wheel command would discriminate physical slip from odometry and input-proxy error.

![Wheel input timing sweep and held-out retreat](advance.png)

## Pickup and placement transfer check

The robot successfully picked up the unpowered cube and subsequently placed it. In this independent maneuver the camera lost the marker on the approach. The recorded carried-object ID became positive at 33.313 s and persisted into set-down. The first post-carry marker observation was at 38.742 s. These constrain acquisition and placement, but no camera measured the cube height during the carry.

We initialized free-cube motor replays at the first, middle and last approach sightings after the pickup command. Each starts with the observed robot pose, head, lift and cube pose, zero initial velocity and a 250 ms settle. Recorded wheel velocities and encoder angles then drive the same frozen model through placement. No grip constraint is enabled.

| Approach initialization | Minimum simulated cube center height from first carried ID to place command | Horizontal error at first placement observation |
| --- | ---: | ---: |
| First sighting (28.735 s) | 22.6 mm, on table | 30.0 mm |
| Middle sighting (30.444 s) | 70.9 mm | 10.8 mm |
| Last sighting (31.600 s) | 70.8 mm | 8.3 mm |

Crossing the first and last robot start times with both observed cube poses reproduced the same split. The early robot start missed with either cube pose. The late robot start carried with both. This establishes that the frozen fork can hold a freely moving cube throughout the observed carry interval under some approach conditions. The result depends on where the robot replay starts, which changes its approach length, initial velocity error, and accumulated pose and controller errors. The crossed test does not isolate which of those effects causes the miss. These are replays of one physical pickup.

![Physical encoder, odometry and cube observations overlaid on the three pickup replays](pickup.png)

To reproduce the pickup and crossed controls from the repository root, run `PYTHONPATH=. python evidence/workshop-cube-contact/motor-replay/pickup.py`.

## Which approach offsets engage the hooks?

We repeated the first-sighting replay at 25 robot starting positions on a 4 mm grid spanning ±8 mm along both initial chassis axes. Only the robot's initial XY translation changed. The cube started at the same observed pose, the wheels received the same targets and the fork had the same geometry.

Three starts held the free cube above 70 mm throughout the physical pre-placement carry interval. All three started 4 mm left of nominal, with 0, 4 or 8 mm forward offset. None of the five purely fore/aft changes yielded sustained carry. Starting 8 mm left missed at all five forward offsets. These are samples from one deterministic replay; the fraction of grid cells is not a physical success probability.

At the first reported lift sample above 40 mm, the cube center in the nominal miss was 29.1 mm ahead and 0.4 mm left of the crossbar center. The successful left-only change put it 26.1 mm ahead and 1.2 mm right. Both hooks then bore load during carry (mean normal load 0.45 N left, 0.49 N right), while the nominal hooks had zero mean load during that interval. The unshifted late-start success reached a similar crossbar-relative pose (25.6 mm ahead, 1.0 mm right). The 40 mm measurements are center-to-center projections in the instantaneous chassis heading, not clearances. Hook loads are simulator outputs sampled every 5 ms. Physical contact and hook loads were unobserved. This provides a contact geometry to check against close-up footage; it does not calibrate a physical approach offset.

![Minimum cube height across early robot start positions](pickup-offsets.png)

## Do the approach sightings support a 4 mm left shift?

The first optical cube observation initializes each replay. We scored the remaining 15 observations of that cube in the robot's horizontal body frame. At each observation we interpolated SDK chassis position and heading, subtracted chassis position from observed cube position, and rotated the vector into forward/left coordinates. We applied the same transform to the simulated cube and simulated published chassis pose. These are marker-plus-odometry estimates, with host receipt timestamps. There is no independent external position measurement here.

The first seven scoring observations select a start position on the existing 25-position grid using planar RMSE alone. The last eight check transfer. At zero assumed delay the unshifted start wins the selection (3.09 mm RMSE); moving 4 mm left raises it to 4.93 mm. The later observations score 6.57 and 6.47 mm respectively. Both replays put the cube about 6.6 mm too far ahead at the last visible frame. Despite that similar approach error, only the left-shifted replay holds the cube.

Repeating the timestamp comparison with assumed 50 and 100 ms image delays also selects the unshifted start. At 100 ms the earliest scoring observation precedes the first replay sample and is excluded. The later scores differ by under 0.1 mm between starts at all three assumed delays, and the ranking reverses at 100 ms. These timing offsets are sensitivity checks, not measured latencies. A fixed lateral adjustment lacks support from the pre-contact sightings. The later unobserved alignment and contact remain unresolved.

![Body-frame cube estimates at the physical observation times](pickup-marker-fit.png)

## What contributes to the final visible forward error?

For the unshifted replay, decompose the predicted minus observed body-frame cube vector at each sighting. First express the difference of robot positions (observed minus simulated) and of cube positions (simulated minus observed) using the measured chassis heading. Then add the change from projecting the simulated relative vector at the simulated heading. The script verifies that these three signed terms sum to the observed residual on both axes at every sample.

| Assumed image delay | Chassis term | Cube world-pose term | Heading term | Total forward error |
| --- | ---: | ---: | ---: | ---: |
| 0 ms | +15.03 mm | −8.41 mm | +0.01 mm | +6.63 mm |
| 50 ms | +11.88 mm | −8.39 mm | −0.00 mm | +3.49 mm |
| 100 ms | +12.81 mm | −8.37 mm | −0.01 mm | +4.43 mm |

Values are for the final visible pre-pickup marker. Forward denotes the signed chassis axis. The chassis term dominates at every tested delay at that sighting. Heading has a larger effect laterally (+2.84 mm at zero delay). During the 2.87 seconds between the first and last sightings the SDK world-frame cube center itself shifts 7.65 mm horizontally. No second landmark was recorded in that window. The cube position and robot odometry share an estimated world frame, so the signed terms are an accounting identity and cannot independently establish physical cube sliding, camera bias or chassis slip.

![Signed chassis, cube and heading contributions through marker loss](range-residual.png)

## Can matching the approach wheel speeds recover the pickup?

Only during the visible approach, reconstruct a pair of wheel target profiles by iterating on clear-table simulated encoder error. The update uses 150 ms preview, a 0.35 correction gain, ±100 mm/s command limits and a 150 ms fade to rejoin the original inputs at marker loss. The lowest clear-table encoder RMSE among nine iterations selects iteration 7. The free-cube replay then uses the frozen profile. All subsequent commands, initial robot pose and physical parameters are identical across conditions. This procedure uses the recorded encoder outputs offline. The actual motor commands are unknown.

With the original cube placement, loaded wheel RMSE falls from 10.91 to 2.50 mm/s and the chassis contribution to forward error at marker loss falls from +15.03 to +2.27 mm. The predicted cube's body-frame forward error changes from +6.63 to −6.15 mm. The robot still misses and its placement error grows from 30.0 to 40.8 mm.

We crossed the original and reconstructed inputs with two horizontal cube placements from the same recording. The second placement uses the last visible world XY retrospectively at initialization and preserves the first observation's height and orientation.

| Wheel inputs | Initial cube XY | Minimum center height during carry | Placement error |
| --- | --- | ---: | ---: |
| Original | First sighting | 22.6 mm | 30.0 mm |
| Reconstructed approach | First sighting | 22.6 mm | 40.8 mm |
| Original | Last sighting | 22.6 mm | 30.4 mm |
| Reconstructed approach | Last sighting | 70.8 mm | 5.9 mm |

In the fourth replay the cube was 25.4 mm forward and 1.0 mm right of the crossbar at the first lift reading above 40 mm. Wheel correction alone reached 26.5 mm forward but 3.3 mm right. The combination recovers the recorded carry and substantially improves the later placement observation, which was excluded from the input and initialization choices. The last sighting cannot independently establish the cube's physical starting position. This single-pickup reconstruction does not justify changing production grip geometry or motor timing.

![Pickup transfer under clear-table wheel reconstruction](pickup-wheel-transfer.png)

Run `PYTHONPATH=. python evidence/workshop-cube-contact/motor-replay/pickup_wheels.py` from the repository root.

## Transfer to five physical Vector 2 pickup attempts

Four shelf pickups visibly carried the cube. On a fifth attempt the robot reported carrying while the overhead footage showed the cube on the shelf. We used those [physical recordings and videos](../../unit3-native-pickup/README.md) as outcome labels. This unit has a printed fork and the workshop run used a different robot and cube. The replays use frozen Vector 2 parameters, the nominal free cube on a level table, and the recorded wheel, head and lift channels. No input reconstruction or placement search was applied to these five attempts.

| Physical attempt | Observed | First sighting | Last sighting | Last sighting, face leveled |
| --- | --- | --- | --- | --- |
| Baseline | Carry | Miss | Miss | Carry |
| Short pulse | Carry | Miss | Miss | Miss |
| Visibly improper engagement | Carry | Miss | Carry | Carry |
| Right-first turn sequence | Carry | Miss | Carry | Dropped |
| False SDK carry | On shelf | On table | Carry | Carry |

Each start uses a same-origin optical cube pose and interpolated robot pose. The first sighting is the earliest available from one second before the pickup command onward. The last sighting precedes the last sub-40 mm lift sample before action completion. Cube height uses the optical center Z minus the SDK chassis-origin Z. The face-leveled control starts at half the nominal cube size and rotates the nearest upper face horizontal with minimum change to orientation. All starts settle for 250 ms with the chassis present. Contact during settling can lift or displace the cube. These initial conditions do not recover the robot's unobserved motor state.

We scored sustained support when the simulated cube center stayed above 45 mm throughout the interval from the pickup action's end to the place command. Simulated post-action center heights in the table-supported outcomes are approximately 22.6 mm. In the face-leveled right-first sequence the center reached 70.5 mm but returned to the table. These heights and the score describe simulated support; the footage independently labels carry without furnishing a vertical trajectory or confirming the modeled seating.

The last-sighting replay reproduced two of four observed carries and produced a carry on the observed miss. Leveling the face changed which two successful pickups were reproduced and retained the false positive. The earliest-sighting replay missed all four real carries. This held-out set exposes errors in both directions. The trial-specific workshop placement correction cannot establish reliable capture or rejection on the second robot.

![Free-cube height across five physical pickup attempts](shelf-holdout.png)

Run `PYTHONPATH=. python evidence/workshop-cube-contact/motor-replay/shelf_holdout.py` to reproduce the comparisons.

## Does starting in motion explain the shelf pickup errors?

At the last visible marker before the lift, the recorded mean tread speeds ranged from 33 to 57 mm/s across attempts on the same unit. We compared two initializations per attempt. One keeps the simulated robot at rest; the other drives its motors through the preceding second of measured wheel speeds, lift heights and head angles. Both settle the face-leveled cube separately on the table, then place it at the last observed horizontal position and orientation relative to the chassis, retaining the existing simulated chassis and motor states. Subsequent motor targets and scoring windows are identical. The cube begins stationary, so the experiment cannot recover any velocity or preload it acquired from earlier contact.

| Physical attempt | Stationary initialization | Moving initialization |
| --- | --- | --- |
| Baseline carry | Carry | Miss |
| Short-pulse carry | Miss | Carry |
| Improper carry | Miss | Miss |
| Right-first carry | Miss | Miss |
| Cube left on shelf | Simulated carry | Simulated carry |

Mean absolute error in the initial mean tread speed fell from 50.4 to 5.0 mm/s. Both initializations reproduced one of the four physical carries and predicted a carry on the filmed miss. The short-pulse replay kept the cube center above 71.7 mm when started moving, while the baseline replay left it at 22.6 mm. Reconstructing the incoming wheel motion changes individual outcomes but does not resolve the grip discrepancy. These simulations use nominal contact geometry for a physical printed fork. The score is sustained vertical support; a matching score does not establish matching fork seating.

![Paired pickup outcomes with stationary and moving motor initializations](shelf-warm.png)

### Cube placement at the start of replay

The last optical pose placed the cube inside the nominal robot contact geometry on four attempts. Initial maximum penetration was 2.11 mm for baseline, 0.00 mm for short pulse, 3.71 mm for improper grip, 1.94 mm for right-first and 4.04 mm for the filmed miss. Maximum penetration is the depth along a contact normal. It can differ from the forward distance needed to clear all contacts.

The third trace in each panel reuses the moving initialization and advances the cube along the robot’s forward axis in 0.1 mm increments until all initial robot–cube penetrations clear. Cube yaw, height, incoming chassis motion and subsequent commands are held fixed. This measures sensitivity to one placement assumption. The physical fork and cube could already have been loaded against one another at the last sighting.

| Filmed attempt | Forward shift to clear overlap | Simulated result after shift |
| --- | ---: | --- |
| Baseline carry | 2.8 mm | Sustained carry |
| Short-pulse carry | 0.0 mm | Sustained carry |
| Improper carry | 9.8 mm | Raised to 68.1 mm, then lost support during scoring |
| Right-first carry | 3.4 mm | Cube stayed on the shelf |
| Filmed miss | 13.8 mm | Cube stayed on the shelf |

Clearing penetration changed agreement from 1/5 to 3/5 with the robot moving. The two changes were recovery of the baseline carry and rejection of the filmed miss. The 13.8 mm shift is substantial relative to the cube. An independent estimate of position before fork contact would distinguish marker registration error from a discrepancy in the nominal fork or its contact geometry. These five labels motivated the diagnostic and cannot independently validate a new placement rule.

### What the overhead camera saw at the last sighting

![Overhead frames at the last pre-lift cube sighting. Green outlines follow the cube’s top face.](shelf-frames.jpg)

In the filmed miss, the top glyph had already moved before the SDK delivered the last sighting. From 422 ms to 167 ms before that event its center moved roughly 14 pixels left, and its top edge rotated about 11° clockwise in the image. By 104 ms after the event, total displacement reached 28 pixels left and the edge had turned about 13°. The recorded motion includes the period used to initialize the simulated stationary cube. The image sequence cannot establish the instantaneous velocity or fork preload at the SDK timestamp. In the successful baseline, the glyph stayed within digitizing precision between 368 and 115 ms before the sighting, then moved about 11 pixels left by 420 ms after it.

The green polygons are manually digitized on the 480 px overhead pane. Coordinates describe the projected glyph; perspective, camera receipt latency, and occlusion of the fork tip prevent a direct conversion to longitudinal fork clearance. The other three exported clips begin 5.6–33.7 s after their last pre-lift sightings, so their later carry labels cannot establish the approach geometry. The [timestamp and corner measurements](shelf-frames.csv) and [frame extraction script](shelf_frames.py) reproduce the plate. A replay that starts before visible cube motion would test the filmed miss without assuming a stationary cube during contact.

### Starting before the cube moves

The baseline carry and filmed miss have overhead approach frames. For each, we ran the same free cube from two observed positions: the first eligible sighting and the latest sighting at least 500 ms before the first annotated frame. Both start with the preceding second of robot motor history, a face-leveled cube, and zero initial robot–cube penetration. The cube moves only through simulated contact after registration. Neither trial was used to tune friction or change geometry.

| Physical outcome | Sighting used | First 1 mm of simulated cube travel relative to final SDK sighting | Predicted outcome |
| --- | --- | ---: | --- |
| Baseline carry | First (−10.13 s) | −119 ms | Miss |
| Baseline carry | Recent (−1.18 s) | +10 ms | Miss |
| Cube stayed on shelf | First (−11.20 s) | −362 ms | Carry |
| Cube stayed on shelf | Recent (−1.32 s) | −183 ms | Miss |

![Recorded glyph motion and simulated cube travel before and after the last sighting](shelf-approach.png)

During the filmed miss, by −167 ms the glyph center had covered 49% of its net image displacement between −422 ms and +377 ms. Over the same interval the first-sighting replay had covered 45% of its net XY displacement, and the recent-sighting replay had covered 12%. The start that follows the observed timing more closely predicts the wrong carry. For the baseline, no glyph displacement was resolved by −115 ms and 11.3 pixels were visible by +420 ms; both starts moved the simulated cube by the latter frame but missed the eventual lift.

The image track measures projected glyph-center displacement in pixels; the simulation measures horizontal cube-center displacement in mm. The fractions describe timing within these short windows; changes in cube orientation or projection can alter them. Camera timestamps are host receipt times. The 1 mm threshold applies only to simulation. No hand-set clearance shift was needed for any of the four starts. Earlier registration resolves the initially overlapping geometry, but the filmed outcomes and approach motion together still constrain the pickup more tightly than a binary carry score alone.

[Sampled values](shelf-approach.csv) · Run `PYTHONPATH=. python evidence/workshop-cube-contact/motor-replay/shelf_approach.py` from the repository root.

### Which surfaces supported the false carry?

On the first-sighting replay of the filmed miss, the nominal left hooks supplied a mean upward force of 0.250 N and the right hooks 0.227 N during the scored carry interval. Net head contact added 0.016 N. The largest single pair on each side was hook slice 1 against a plastic cube-shell surface. These are signed world-vertical forces on the cube from the MuJoCo contact solver, sampled at the control ticks. The physical recordings contain no fork load measurement.

We repeated the runs with the registered 58 convex parts from the intact forks7 print STL. The wrist mass, controller, cube, motor history and contact properties were held fixed. From the first sighting, the printed geometry reproduced the filmed miss and the shelf supplied 0.491 N in the scoring window. By −167 ms it had predicted 51% of its XY travel across the annotated window (nominal 45%, filmed glyph 49%). The recent-sighting printed replay also missed but had essentially no displacement by that frame. Both printed starts still missed the filmed baseline carry.

As a transfer check, we froze the first-sighting rule and tested the other three filmed carries (short pulse, improper engagement, and right-first). Both geometries missed all three. Across the five distinct attempts the printed model rejected the one real miss and missed all four real carries with this initialization. The printed geometry improves the load path on one case. Reliable grip is still unresolved; the actual fork tooth condition at recording time is unknown.

![Forces on the cube with the nominal fork](shelf-loads.png)

![Forces on the cube with the printed fork](shelf-printed-loads.png)

[Printed-fork motion against video](shelf-printed-approach.png) · [Nominal contact pairs](shelf-loads.csv) · [Printed contact pairs](shelf-printed-loads.csv) · [Printed transfer scores](shelf-printed-first-transfer.csv)

To reproduce, build the registered fixture using the instructions in [the printed fork comparison](../../unit3-printed-fork-contact/README.md), then run the approach script with `--printed-fixture /path/to/fixture.xml`. The printed fork exporter now disables the stock hook slices and uprights when replacing the fork. Earlier three-box fixtures contain no hook slices; full-body scenes can contain both. The motor replay uses the fixture’s meshes and the complete robot’s contact settings.

### Does wrist timing explain the missed lifts?

We replayed all five first-sighting starts twice for each fork. The original run drove the lift with the recorded encoder height as its target. From the baseline carry alone we measured the simulated delay in crossing 50, 60 and 70 mm on the final raise and took the median (14 ms for each geometry). The second run advanced only the lift target by this interval. The other four attempts used the frozen lead, their original wheel and head targets, and their original cube placement.

| Filmed attempt | Printed-fork lift RMSE before → after (mm) | Highest simulated cube center during raise, original → advanced (mm) |
| --- | ---: | ---: |
| Baseline carry (calibration) | 3.09 → 2.20 | 22.88 → 22.92 |
| Cube left on shelf | 4.24 → 3.52 | 23.59 → 23.55 |
| Short-pulse carry | 2.14 → 1.45 | 22.85 → 23.24 |
| Improper carry | 2.57 → 2.09 | 26.49 → 26.49 |
| Right-first carry | 3.46 → 2.59 | 23.19 → 23.34 |

A resting cube center is about 22.65 mm high here. With the printed fork, the four filmed carries all failed during initial elevation: even the largest rise was under 4 mm. With nominal stock hooks the improper-grip replay reached 76.8 mm during the stroke and subsequently dropped the cube. The same failed carry score therefore covers different contact failures. The 14 ms advance improved encoder tracking on all four held-out attempts for both geometries. It changed zero carry decisions.

The traces use the SDK's reported lift height. RMSE is evaluated at physical sample times from 0.4 s before through 0.7 s after the recorded 60 mm crossing (18 readings per trial). Crossing times are linearly interpolated between readings. A 14 ms lead is an offline control for lag introduced by replaying measured outputs through a servo; these data do not independently identify firmware command latency. Physical cube heights were not measured. The physical comparison is the filmed carry outcome.

![Recorded and simulated wrist heights with free-cube height on the printed fork](shelf-printed-stroke.png)

[Nominal fork comparison](shelf-stroke.png) · [Printed-fork measurements](shelf-printed-stroke.csv) · [Nominal-fork measurements](shelf-stroke.csv). Add `--stroke-test` to either approach replay command to reproduce.
