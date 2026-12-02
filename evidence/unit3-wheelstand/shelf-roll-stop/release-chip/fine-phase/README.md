# Can the cube packet clock hide the impact?

The fixed shelf and pickup landings can both produce a transmitted peak as large as the physical peak. Sampling time alone still gives a poor match to the sequence of signed X, Y and Z readings.

| Release | Physical peak | Range maximum among qualifying phases | Best impact error, 5 ms grid → 1 ms grid | Error on following five slots at best fine phase |
|---|---:|---:|---:|---:|
| Shelf | 3.83 g | 6.78 g | 1.615 → 1.610 g RMS | 0.609 g RMS |
| Pickup set-down | 4.02 g | 4.81 g | 1.297 → 1.297 g RMS | 0.937 g RMS |

For each event we varied the release time within the 30 ms packet period in 1 ms increments, the physics timestep. Exactly 10 of 30 phases put two consecutive readings below 0.05 g in the observed slots. The peak is the greatest vector magnitude in the next three slots. The error compares all nine signed components in those slots. The best phase was selected separately on each event, so errors are optimistic. Matching peak magnitude alone did worse: the closest pickup peak was 4.31 g at 4 ms, where XYZ error reached 1.845 g.

Every packet at the six original phases matched its archived baseline. Across the thirty phases final travel varied by less than 1e−10 mm in each release. The chip location, materials, initial velocities, pose, firmware-equivalent packet path and sensor settings were fixed. A different physical release or sensor response remains possible.

![Measured and simulated signed impacts with all qualifying phases](phase-overlay.png)

The band is a pointwise envelope; different phases can define different boundaries. The dashed line follows one phase for all ten slots. The five slots after the dotted line are excluded from phase selection. [All phase scores](scores.csv). Run `uv run --with matplotlib python compare.py` with the web dependencies installed.
