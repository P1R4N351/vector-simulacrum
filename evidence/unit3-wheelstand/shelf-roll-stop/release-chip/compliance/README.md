# Do softer rubber corners recover the recorded impacts?

The canonical 8 ms rubber contact time constant gave the lowest shelf impact error averaged over the two qualifying acquisition phases. It also gave the lowest mean on the independent pickup set-down. None of the settings reproduced the measured three-axis impact.

| Rubber contact time | Shelf mean XYZ RMSE | Pickup mean XYZ RMSE |
|---|---:|---:|
| 4 ms | 1.900 g | 1.825 g |
| 8 ms | 1.893 g | 1.508 g |
| 16 ms | 1.920 g | 1.804 g |

Each row replays the same two releases through the canonical browser physics and cube packet model. Only the solver time constant for the eight rubber corners changes. The center sensor, shell contacts, friction, release pose and velocity remain fixed. All three settings reproduced the observed pair of low-force samples at the same two of six phases per recording. The table equally weights those phases to avoid selecting the most flattering phase independently for each stiffness. It scores the three XYZ slots immediately after the pair.

At the previously plotted phases (10 ms shelf and 0 ms pickup), increasing the time constant from 8 to 16 ms moved the shelf error by just 0.0002 g. At the other pickup phase (5 ms), the same change raised error from 1.719 to 2.308 g. These two events give no basis for changing the nominal material setting. They do not measure the stiffness of the actual rubber. The interrupted shelf pickup in December is a separate event.

![Recorded and modeled cube impact against rubber contact time](overlay.png)

[All 36 cases, including the five following slots](scores.csv). Run `uv run --with matplotlib python compare.py` after installing the web dependencies. The script checks both 8 ms packet streams against the [archived baseline](../../release-pitch/README.md).

## Which surface carries the impact?

Both simulated cubes land on rubber first, 22 ms after release. In the shelf replay the plastic shell contacts the table 1 ms later. It carries 44.7% of the integrated table-normal impulse in the first 60 ms. In the pickup replay shell contact begins 4 ms after the rubber and carries 15.2% over the same window. Contact onset uses a 0.001 N reporting threshold. These shares describe the simulated contact geometry.

The largest raw chip acceleration over 200 ms on the shelf is a later shell-only strike (13.54 g at 95 ms, 5.94 N shell normal force). On pickup the largest raw acceleration is the first rubber-only strike (5.75 g at 22 ms, 2.54 N corner normal force). At the previously selected packet phases, the largest transmitted XYZ magnitudes anywhere in the same runs are just 1.15 and 1.78 g respectively. The solver produces short, strong impacts; the filtered, range-limited and subsampled output presents a different waveform. These traces do not identify which surface the real cube landed on.

![Simulated contact material and chip input versus transmitted samples](contact-load.png)

[Force and timing measurements](contact-load.csv). Run `uv run --with matplotlib python contact_plot.py`. The force observer samples each 1 ms physics solution. Both packet streams matched the archived controls exactly. Dots show nominal slot time in the simulated cube app.
