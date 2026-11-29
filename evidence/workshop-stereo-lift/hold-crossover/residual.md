# Can an average trajectory correction predict the next session?

A command-timed correction trained on twelve earlier docked lowers reduced mean per-move height RMSE on sixteen held-out lowers from **1.75 to 1.36 mm**. Fourteen of the sixteen trajectories improved. The same correction made the predicted minimum height worse on moves that physically settled without a rebound.

| Held-out group | Count | Mean trajectory RMSE, baseline → corrected | Mean absolute minimum-height error, baseline → corrected |
|---|---:|---:|---:|
| Encoder rebound | 12 | 1.85 → 1.44 mm | 2.56 → 1.13 mm |
| Zero encoder rebound | 4 | 1.47 → 1.14 mm | 0.52 → 1.60 mm |

![Training residuals and held-out fork trajectory errors](residual-test.png)

Each training move came from the earlier [first stereo run](../recovery/README.md) or its [independent repeat](../recovery-repeat/README.md). Each commanded a 64→52 mm lower with a 0.6 s requested duration. We ran the same frozen canonical simulator on each session's preceding raises, pauses and lowers. Every 25 ms we averaged measured minus simulated fork height over the available training trajectories. The correction starts at zero, uses zero at unsupported knots, and interpolates between knots. Its only inputs during testing are the simulated height and elapsed command time.

Scores give equal weight to each held-out move, with the physical and corrected predictions compared on the same SDK samples. Windows end at the earlier of 1.5 s after command or 0.5 s after physical return, to exclude the following raise or cleanup. Counts by rebound outcome are retrospective. No outcome label enters the prediction. This estimates apparent encoder height only; it does not exert force, predict the in-position bit, or change the simulated cube contact. The loss of minimum-height accuracy on fast settles matters for contact, so this profile remains a diagnostic.

[Correction knots](residual-profile.csv) · [Held-out rows](residual-test.csv) · [Reproduce the fit and plot](residual.py) · [Baseline held-out physical and simulated traces](replay.md). Run python residual.py here with NumPy and Matplotlib. To regenerate the earlier canonical replay CSVs, run hold_replay.py with the target session directory as its argument.
