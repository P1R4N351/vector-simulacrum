# Does the printed fork still have the cube when lowering starts?

In the physical R5 recording the fork is high at 39.776 s (frame 349), and both cube and fork descend immediately afterward. The SDK reports the lift at 90.31 mm from 39.415 through 39.765 s. A successful contact replay must keep the cube elevated at least through this 350 ms interval before an impact comparison is meaningful.

![Time remaining off the shelf for the two initialization methods and solver steps](coupled-hold.png)

We drove the fork and both lift links using the recorded SDK lift and chassis pitch, rotating about a fixed front axle. Wheel speeds are zero through the hold. The cube is free under gravity with the measured post-reverse gravity direction. Its yaw and exact position on the fork are unknown. We sampled eight yaw angles at 45° increments, forward offsets of −6, 0 and +6 mm, side offsets of −3, 0 and +3 mm and vertical offsets of −6, 0, +6 and +12 mm about the nominal carry offset. We excluded initial intersections. Each trial ended at first shelf contact or the end of the replay window.

| Initialization | Eligible placements per solver step | Reached shelf before descent | Latest first shelf contact after start |
|---|---:|---:|---:|
| Release from clear sampled pose | 48 of 288 | 48 | 128 ms |
| Lower to first fork contact, back off at most 0.1 mm, release | 24 of 288 | 24 | 121 ms |

For the second initialization, vertical access to the fork was required. Half the 48 clear pose rays reached the shelf first. Some vertical starts converge to the same seat, so these counts describe a grid, not independent trials. The result held at both 1 and 0.5 ms. Even the longest-lived placement hit the shelf more than 220 ms before the first measured lift descent interval. No simulated case reached the filmed release in the carried state.

The printed fork fixture uses 58 convex pieces from forks7.stl. Its active geometry represents the intact print; the physical unit had a reported missing tooth. The observation constrains support and the path into engagement. These rigid starts omit preload, flex and the contact history of pickup. The sampled poses cannot rule out a retaining seat between grid points or one that requires sliding the hook in from the side. Changing impact timing would leave this earlier failure intact.

[All starts and exclusions](coupled-hold.csv) · [Physical set-down frames](README.md) · [Earlier static carry test](../static_support.py). Run coupled_hold.py with the printed-fork fixture built by [build_fixture.py](../../../unit3-printed-fork-contact/build_fixture.py), SDK visual assets, web dependencies, MuJoCo 4.0.1, SciPy, Matplotlib and NumPy. Tested fixture SHA-256 is 4867e81c8d8d92ad3abc621d920af9b550c001e5d8f81d8443d1e84a069b8230.
