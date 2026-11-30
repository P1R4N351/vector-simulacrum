# Can chip orientation explain the impact?

![Physical and simulated specific-force magnitudes](axis-fit.png)

A rigid rotation preserves acceleration magnitude. The gray envelope covers 54 qualifying combinations of chip location and acquisition phase in each previously published free-cube replay. Individual envelope limits can come from different simulations. Both recordings start at the observed pair of low-force samples. We allowed a different rotation, site and phase for each recording, even though a real chip has a fixed mounting. At every site and phase we fitted a proper orthogonal rotation by SVD to minimize signed XYZ component RMS on samples 3–5. Samples 6–10 were withheld.

| Recording | Best rotated fit, g RMS | Same case before rotation | Following five, rotated | Following five, original |
|---|---:|---:|---:|---:|
| Shelf wheelstand release | 1.210 | 1.690 | 0.696 | 0.644 |
| Pickup set-down | 0.949 | 1.265 | 0.903 | 1.029 |

Even this optimistic fit leaves about 1 g component RMS in the impact window on each recording. The shelf-selected rotation worsens the following five samples of that recording. Rotating the output axes alone cannot explain these two impact sequences within the sampled sites, phases and frozen release conditions. The analysis does not establish the cause. Chassis and fork support during release are absent from these free-cube trajectories. Impact timing, starting motion, and contact mechanics all remain candidates. The measured specific-force sequences constrain a future coupled replay.

Run axis_fit.py here with NumPy and Matplotlib. Inputs and acquisition details are in [the baseline](README.md). [All scores](axis-fit.csv)

## Transfer to the independent set-down

Freeze the location (−15, +15, +15 mm) and rotation selected on the shelf. At that location, two of six pickup phases reproduce the observed pair below 0.05 g. The shelf phase of 10 ms fails that criterion. Both qualifying pickup phases are shown, without selecting on pickup impact error. The comparison uses the same off-center location in each pair.

| Pickup phase | Original → frozen rotation, impact RMS (g) | Original → frozen rotation, next five RMS (g) |
|---|---:|---:|
| 0 ms | 1.352 → 1.336 | 1.007 → 1.175 |
| 5 ms | 1.866 → 1.836 | 0.938 → 1.039 |

The shelf rotation reduces pickup impact error by under 2% at either phase and increases the following error by 11–17%. The two records give no support for adopting this mounting adjustment. A coupled fork–cube replay would test a different mechanism.

![Signed XYZ pickup traces at both qualifying phases](axis-transfer.png)
