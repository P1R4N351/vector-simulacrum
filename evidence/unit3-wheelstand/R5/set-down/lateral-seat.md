# Lateral entry onto the printed fork

The real R5 cube stayed raised through at least 350 ms of stationary lift before the set-down. We tested whether contact history during a sideways entry could establish a retaining seat on the fork.

![Shelf-contact time versus lateral position at release](lateral-seat.png)

We used the same printed fork fixture and lift links as the [vertical placement replay](coupled-hold.md). We held the tool at the average recorded lift and pitch over 39.415–39.765 s. The free cube started 65 mm to either side of the carry center at the observed gravity direction. A moving spring target guided it laterally to the center over 500 ms, then rested there for 100 ms. We compensated gravity during insertion and capped the additional spring force at one cube weight. The force was applied at the center of mass, leaving the cube free to rotate on contact. We then removed all assistance. This is an artificial way to explore reachable seats; the real robot approached the cube on the shelf.

For each side we tested eight yaw angles, three forward offsets and four vertical offsets. Of 192 entries at each solver step, 176 contacted the fork during insertion and 16 missed. All finished within 9.8 mm of the centerline. None remained clear of the shelf for the recorded 350 ms. The longest time to shelf contact was 154 ms at a 1 ms solver step and 153 ms at 0.5 ms.

At the 1 ms step, 32 of the 176 fork-contact entries finished insertion within 5° of the recorded gravity direction. The last of those reached the shelf by 147 ms. The median gravity-direction error over the 176 entries was 16°. The 5° subset is a sensitivity check, not a measured angular uncertainty. Even matching the gross carry orientation at release did not reproduce retention along these lateral paths.

The tested fork has the intact printed geometry. The actual broken tooth, material deformation, seating under the cube's shelf load, and fore-aft pickup motion remain relevant differences. The experiment supplies no measured friction coefficient or justification for a simulated latch.

[1 ms trials](lateral-1ms.csv) · [0.5 ms trials](lateral-0.5ms.csv). Run lateral_seat.py with the fixture described in coupled-hold.md at --step-ms 1 and 0.5, then lateral_plot.py.
