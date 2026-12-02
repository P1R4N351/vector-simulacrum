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
