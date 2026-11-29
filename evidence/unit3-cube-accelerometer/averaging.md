# How much cube acceleration noise survives averaging?

At side rest, averaging four successive packet means reduced the recorded three-axis deviation from 2.27 to 1.16 mg. The canonical web sensor predicted 2.36 to 1.22 mg. On the shelf during the separate undock check, four-packet averages still differed by 2.07 mg against a stationary prediction of 1.17 mg.

![Recorded and simulated changes after averaging packet means](averaging.png)

| Capture | 1 packet, physical / simulated | 4 packets | 16 packets |
|---|---:|---:|---:|
| Upright rest | 2.31 / 2.35 mg | 1.43 / 1.18 mg | 0.58 / 0.60 mg |
| Independent side rest | 2.27 / 2.36 mg | 1.16 / 1.22 mg | 0.66 / 0.59 mg |
| Undock check | 3.47 / 2.35 mg | 2.07 / 1.17 mg | 0.82 / 0.61 mg |

For each packet we averaged its three raw XYZ slots. Within each run of packets we formed disjoint pairs of equal-length blocks, differenced the two block means, and computed the square root of half the mean squared vector difference. The result is in thousandths of g. Pairing restarts after receiver gaps longer than 0.20 s or backward timestamps. Block size counts packets; batching and missing notifications preclude precise sensor-time windows.

Thirty-two realizations of the unchanged Vector 2 web cube sensor used constant gravity matched to each capture’s mean XYZ counts. We matched packet counts and split positions. Shading shows the 5th–95th percentiles across simulation seeds. Upright rest contributed to the original noise calibration. Side rest supplies a check at another orientation. The undock capture includes a robot movement attempt, while its simulation is a stationary reference.

At four packets, shifting the initial block boundary changed upright deviation to 1.20–1.43 mg and undock deviation to 1.51–2.29 mg. The upright deviation therefore depends on alignment. The undock check showed excess variation across these alignments, though it cannot identify the disturbance or establish fork contact. The 16-packet undock result uses just five disjoint comparisons at the default alignment. We retain the shared rest-noise parameters.

[Per-axis results, simulation envelope and alignment sensitivity](averaging.csv) · [Analysis](averaging.py) · [Canonical sensor runner](averaging.mjs) · [Earlier within-packet comparison](noise-increments.md)
