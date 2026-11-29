# Does the relationship between fork dip and ready time transfer?

Deeper dips tended to accompany later ready flags on the first twelve physical lowers (Spearman rank correlation **0.79**). The relationship weakened on the sixteen held-out lowers (**0.40**). A distribution drawn from earlier physical measurements predicted the range of outcomes better than the deterministic simulator. Keeping each earlier dip paired with its own ready time gave little extra benefit.

![Earlier and held-out physical outcomes beside canonical outcomes and independently recombined pairs](spread.png)

| Forecast for the held-out lower | Mean joint energy score (lower is better) |
|---|---:|
| Canonical replay at that move's command times | 2.294 |
| Single point at earlier physical means | 1.437 |
| Draw dip and ready time independently from earlier moves | 1.002 |
| Draw a complete earlier physical pair | 0.994 |

Ten of sixteen moves favored the paired distribution over independent draws. Its score advantage was 0.018 on the first eight and −0.002 on the last eight. Dropping one earlier trial at a time moved the overall advantage between −0.002 and +0.016. This sample supports representing variation, but it gives weak evidence for this particular coupling. Three held-out dip depths and two ready times fell outside their respective training ranges.

Dip is 52 mm minus the lowest SDK height after the flag clears through its first return. A negative dip means that even the lowest sampled height was above 52 mm. We use the same definition on physical and simulated packets. The training set is the two earlier stereo sessions, six identical 64→52 mm lowers each. Each held-out forecast uses only the training distribution or the canonical simulation. The energy score is the mean distance from a prediction draw to the observation minus half the mean distance between two independent draws. Distances use the training standard deviations (1.161 mm and 0.240 s) to put both coordinates on comparable scales. The score has no interpretation as a percent accuracy. Repeated moves all come from one robot.

Sampling an earlier output pair alone would supply neither a continuous fork path nor a contact force. This comparison establishes an empirical benchmark for a future physical controller candidate.

[Per-move scores](spread-scores.csv) · [Reproduction script](spread.py) · [Physical recording](README.md) · [Earlier trajectory correction](residual.md)
