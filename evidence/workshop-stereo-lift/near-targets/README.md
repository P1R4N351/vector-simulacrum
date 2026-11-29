# A settled fork treats nearby SDK targets as already reached

After lowering to 52 mm, the physical robot received targets of 49, 51, 53 and 55 mm twice each. All eight actions succeeded. Every encoder sample stayed at its pre-command value for the following 1.6 s, and the in-position flag stayed set. The largest difference between requested and observed starting height was 4.05 mm. This extends the earlier [exact-repeat and wait comparison](../reissue/README.md) to distinct targets.

![Eight physical and simulated lift probes before and after the action change](near-targets.png)

The previous web simulator moved on every probe (0.34–3.78 mm) and cleared its in-position flag each time. The revised SDK action skips a motor retarget when the lift is settled and its reported height is within 5 mm of the clamped request. All eight revised replays reproduce the observed zero excursion and asserted flag. Absolute settled heights still vary across physical trials (50.26–53.70 mm) while this replay settles at 51.30 mm. The earlier held-out 16-command pace run reproduced its archived simulation packets and returns byte for byte after this change.

The 5 mm default comes from the reference action constructor. The SDK handler uses that default and the engine checks for a stationary lift already within tolerance before sending a motor command. The simulator uses its existing in-position state to represent a settled fork. Direct motor commands continue to retarget the joint. These measurements cover one unloaded docked unit and do not establish the exact boundary or response under external load. [Reference constructor](https://github.com/kercre123/victor/blob/master/engine/actions/basicActions.h) · [Reference action](https://github.com/kercre123/victor/blob/master/engine/actions/basicActions.cpp) · [SDK dispatch](https://github.com/kercre123/victor/blob/master/engine/robotEventHandler.cpp)

Each cycle raised to 64 mm (0.60 s requested), waited 0.50 s, lowered to 52 mm (0.45 s requested), waited 0.25 s and requested the probe target for 0.45 s. Probe order was 51, 55, 49, 53, 53, 49, 55, 51 mm. All 621 SDK state packets indicated dock contact. The lift was lowered after cleanup and charging verified.

[Physical SDK stream](sdk.csv) · [Original replay](original.csv) · [Revised replay](replay.csv) · [Action returns](returns.csv) · [Excursions](excursions.csv) · [Analysis](compare.py). From this directory run python3 ../reissue/replay.py . then python3 compare.py.
