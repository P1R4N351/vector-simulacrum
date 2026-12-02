# Clearance between the rubber and rigid shell at landing

At the recorded starting attitudes, when the lowest undeformed rubber corner touches a plane, the canonical shell clears that plane by just 0.228 mm on the shelf run and 0.267 mm on pickup. These small clearances permit the [early plastic contact](../compliance/README.md#which-surface-carries-the-impact) in the simulated landings. The rendered mesh sits 1.146 and 1.431 mm above the same plane at those poses. A visible gap in the viewer is therefore a poor indicator of physical separation.

We repeated the free-cube releases using the widths from the [stock cube photograph](../../../../cube-visible-support/photo-spans.md), 43.5 mm for the rigid rails and 44.7 mm for the rubber span. Only horizontal outer edges beyond 21 mm from the center were remapped. Height, chip position, initial lowest-corner clearance, inertia, friction and solver parameters were held fixed. This tests apparent widths measured in one image. Pad rounding and load-dependent compression remain unmeasured.

| Release | Shell clearance, canonical → photo (mm) | Mean impact error, canonical → photo (g RMS) |
|---|---:|---:|
| Shelf | 0.228 → 0.359 | 1.893 → 2.044 |
| Pickup set-down | 0.267 → 0.498 | 1.508 → 1.682 |

Means equally weight the same two qualifying phases per release under both geometries. Three of the four phase comparisons worsened. The photograph-derived change increases shell clearance but does not improve the impact fit across these events.

![Undeformed support geometry and dynamic impact comparisons](geometry.png)

[All phases and optical clearances](scores.csv). Run `uv run --with matplotlib python compare.py /path/to/Victor_cube_rig.obj` with web dependencies installed and the [pinned optical reference](https://p1r4n351-vector-simulacrum.static.hf.space/robot/sdk/Victor_cube_rig.obj). The script uses the directions of gravity from the two replay orientations, projects the box corners and referenced mesh vertices onto each floor normal, and verifies archived canonical packet counts.
