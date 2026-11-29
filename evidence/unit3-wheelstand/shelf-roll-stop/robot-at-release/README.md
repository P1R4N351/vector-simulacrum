# What was the robot doing when the cube landed?

The two impacts occurred during different robot behaviors. The shelf recording catches the robot recovering from a tilted posture after a roll attempt. The pickup recording catches the **set-down** following inward transport. It is a pickup *run*, but the impact itself happened after the set-down command.

![Robot telemetry and accelerometer packet ranges on the same receipt clock](release-context.png)

Time zero (dotted) is the host receipt of the packet containing the two low-force slots. The red dashed line is the receipt of the physical peak packet. Each blue vertical bar spans the smallest to largest of the three accelerometer magnitudes in a received packet. Robot markers are individual SDK receipts. Radio and SDK delivery latency were not measured, so this alignment does not identify the instant of fork separation.

- **Shelf.** From −77 to −14 ms, SDK lift height fell from 34.04 to 31.66 mm (−38.3 mm/s). At −14 ms the chassis pitch estimate was 37.7° and the wheels reported −49/−48 mm/s. By +126 ms pitch had fallen to 4.5° and head gyro Y reached +6.41 rad/s. The free cube replay omits this moving robot.
- **Pickup set-down.** From −97 to −45 ms the lift fell from 58.82 to 27.95 mm (−591.1 mm/s). From −45 to +22 ms it rose slightly to 28.62 mm. Both wheels reported zero throughout the plotted impact interval. The rapid descent and subsequent stop are distinct possible release conditions.

**The set-down packet stream has a timing gap at exactly the interval of interest.** There were 284.599 ms between receipts spanning the fast fork descent, then just 0.105 ms between the packet immediately preceding time zero and the low-force packet. The next packet (containing the peak) arrived 38.773 ms later. The preceding packet also ended with a 0.036 g sample. Receipt spacing cannot distinguish delayed delivery from missing notifications or reconstruct their acquisition times. The two low-force slots *within* the time-zero packet remain usable. On the shelf, the corresponding three receipt intervals were 22.45, 33.98 and 19.03 ms. [Receipt interval measurements](receipt-gaps.csv)

## Does the cube inherit the lift’s downward speed?

We took the last decreasing adjacent pair of robot-state samples wholly within the 250 ms before each low-force packet receipt. We tested each interval velocity as initial cube vertical velocity in **both** canonical free-cube releases. This maps a chassis-relative encoder displacement to world vertical speed as a sensitivity test. Chassis pitch, fork geometry and slip prevent treating either encoder rate as a measured cube velocity. The 3 mm clearance, horizontal velocity, roll, sensor location and six phases match the [camera-constrained baseline](../release-pitch/README.md).

| Initial vertical speed | Shelf phases matching the pair | Best shelf impact RMS | Set-down phases matching the pair | Best set-down impact RMS |
|---|---:|---:|---:|---:|
| 0 mm/s | 2/6 | 1.615 g | 2/6 | 1.297 g |
| −38.3 mm/s (shelf lift) | 1/6 | 1.647 g | 1/6 | 1.651 g |
| −591.1 mm/s (set-down lift) | 0/6 | — | 0/6 | — |

The fast encoder descent cannot simply be copied into this 3 mm drop. An ideal point already descending at 591 mm/s travels about 6.40 mm in 10 ms under gravity, the nominal time between the two low-force samples. Rotation and contact alter the lowest corner’s motion. A near-zero sensor reading alone does not prove that all cube contacts have opened. The fork stopping or continuing to support the cube before separation remains a physical distinction to measure.

Both zero-speed controls reproduced the archived baseline packets byte for byte. The RMS averages the next three XYZ samples after the required pair; phases are optimized independently, so it is an optimistic error. [All 36 scores](scores.csv) · [Simulated packets](packets.csv.gz) · [Shelf state and actions](../S22B/) · [Set-down state and actions](../../R5/)

Run replay.py here with web dependencies installed; then run analyze.py with NumPy and Matplotlib. The latter also works directly with the published packets.
