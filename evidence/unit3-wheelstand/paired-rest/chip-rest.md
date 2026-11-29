## Held-out cube accelerometer at rest

The November 29 capture supplies 1,382 packets after dropping the first and last seconds and 18 exact consecutive repeats in the interior. The physical cube was nearly upright. Run the stock Vector 2 cube sensor from the canonical web interface under constant [0,0,1] g for the same number of packets, with its frozen scale, bias, filter, quantizer and noise parameters. Each of 32 seeds supplies one complete replay. Reported intervals describe seed variability at this input; they exclude uncertainty in the real mounting and environment.

| Measurement | Physical | Simulation median |
|---|---:|---:|
| Magnitude of mean force | 971.02 mg | 970.82 mg |
| X slot standard deviation | 2.15 mg | 1.99 mg |
| Y slot standard deviation | 2.32 mg | 2.34 mg |
| Z slot standard deviation | 2.82 mg | 2.67 mg |
| X packet-mean standard deviation | 1.25 mg | 1.15 mg |
| Y packet-mean standard deviation | 1.36 mg | 1.35 mg |
| Z packet-mean standard deviation | 1.64 mg | 1.54 mg |

A packet mean retains 58.0%, 58.6% and 58.3% of individual-slot scatter on the three physical axes. This is close to the 57.7% expected for three independent samples with equal variance. At one packet the physical X and Z scatter exceed the model medians by 8.0% and 6.8%, respectively. All three four-packet standard deviations are within 5% of their replay medians. At 16 packets, Y falls 18.5% below and Z sits 12.4% above the median. Only 86 non-overlapping groups remain at that averaging scale. Grouping is by retained packet order, not by equal wall-clock duration. No parameter was fitted to this capture.

[Noise across averaging windows](chip-rest.png) · [Physical results and seed intervals](chip-rest.csv). Run python chip-rest.py from this directory with Node, NumPy and matplotlib installed. The replay helper imports the checked-in web sensor and Vector 2 parameter export directly.
