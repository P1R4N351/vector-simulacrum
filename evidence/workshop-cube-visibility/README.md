# Docked workshop Vector sees unpowered cube markers

The operator confirmed that the nearby cubes have no batteries and include Cozmo cubes. The SDK reported one object ID as BLOCK_LIGHTCUBE1. That classification identifies the visual marker recognized by the robot. The physical cube model corresponding to that ID remains unverified. Two SDK cube connection attempts returned false. The robot stayed docked and no drive commands were sent.

Across two sweeps the same ID appeared in 7/7 observation windows at 0 degrees, 5/5 at +15, 3/3 at -6, and 0/5 at -12. Each window lasted 2.5 seconds and started after the head action completed. The second sweep changed the order and used no Bluetooth commands. These are counts of windows with any SDK observation; the event stream does not report a result for every processed frame. The result constrains passive visibility in this particular dock and cube layout. Intrinsic camera limits, occlusion and detector behavior remain confounded.

In the repeat, median SDK world-frame cube height per window ranged from 52.7 to 53.3 mm at +15 and 55.5 to 56.1 mm at 0. This is apparent pose variation with head angle for a stationary target. No independent measurement of cube height was available. The final SDK battery reading was full, 4.10 V, on the charger platform with charging false.

Each subdirectory contains the head encoder trace, settled window summaries and accepted cube observations within the windows. All times are relative to that run's start. The visualization aligns the first window of each run to zero. Run compare.py with NumPy and Matplotlib to regenerate it.
