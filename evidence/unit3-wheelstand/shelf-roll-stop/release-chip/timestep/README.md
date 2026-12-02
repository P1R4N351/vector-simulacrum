# Does finer contact integration recover the transmitted impact?

The robot and cube settle at the canonical 1 ms step before each release. During landing only, the solver advances one, two, four or eight times for every original millisecond. The sensor filter receives the final raw sample on each original 1 ms boundary. The frame and packet clocks, filter coefficients, release settings and acquisition phases stay fixed. The recorded inputs are two distinct physical events.

| Landing solver step | Shelf impact XYZ RMSE | Pickup set-down impact XYZ RMSE | Shelf travel | Pickup travel |
|---|---:|---:|---:|---:|
| 1 ms | 1.893 g | 1.508 g | 11.51 mm | 10.99 mm |
| 0.5 ms | 1.880 g | 1.657 g | 11.79 mm | 10.97 mm |
| 0.25 ms | 1.868 g | 1.460 g | 11.97 mm | 10.90 mm |
| 0.125 ms | 1.851 g | 1.599 g | 11.90 mm | 10.91 mm |

Every solver step reproduced the pair of low-force samples at the same two of six phases in each event. Errors equally weight these phases and compare the following three transmitted XYZ samples. Travel is center displacement after 200 ms. Subdividing the step eightfold reduced shelf error by 2.2% and increased independent pickup error by 6.0%. The pickup impact sequence remains sensitive to numerical resolution even though travel changes by under 0.1 mm. This comparison does not establish the continuous-time waveform or a better material fit. The canonical solver step remains 1 ms.

![Both physical impact traces and four integration steps at the previous baseline phases](impact.png)

[All 48 cases](scores.csv). Run `uv run --with matplotlib python compare.py` from this directory after installing the web dependencies. The script checks canonical packets against archived controls and checks packet times, slots and delivery steps at every resolution.
