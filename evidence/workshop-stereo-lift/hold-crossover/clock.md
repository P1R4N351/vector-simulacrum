# Why trial 16 appeared to reverse in the wrong direction

The camera host received frame 863 **285 ms** after frame 862, although their ZED driver timestamps advanced by only **67 ms**. Using host receipt time selected frame 863 for the encoder trough; the driver clock selects frame 866. This three-frame difference reverses the measured sign in both eyes.

| Clock used to choose frames | Trough / in-position frames | Left fork rise | Right fork rise |
|---|---|---:|---:|
| Camera receipt | 863 / 868 | −9.33 px | −11.16 px |
| ZED driver | 866 / 870 | +6.49 px | +7.82 px |

![Delay across the session and the timing of the final fork motion](clock-check.png)

This comparison uses the same tracker, template, encoder endpoints and pixels. Checking the original rectified stereo JPEGs before video encoding gives the same signs and integer displacements (−9 / −11 px and +6 / +8 px). The encoder recovered 3.11 mm. Camera delivery delay explains the apparent direction disagreement on this trial.

The clock correction sets a single time origin from the median receipt-minus-driver difference before the ninth lowering command. It then uses driver frame intervals directly through the rest of the session. On lowers 9–16, optical confirmation at both eyes rises from **3 of 7** encoder rebounds to **5 of 7**. The two newly corroborated trials are 9 and 16. Across all 16 lowers, eight of twelve encoder rebounds now clear the original thresholds (more than 0.5 px rise in each eye and minimum template correlation of 0.85). These observations support using the driver timestamps for this recording. They do not establish absolute camera exposure time relative to encoder acquisition or calibrate millimeters per pixel.

[Rectified raw endpoint frames](raw-endpoints.jpg) · [Endpoint measurements](clock-endpoints.csv) · [Driver frame times relative to the first cropped frame](driver-relative.csv) · [Reproduce using the published video](clock_check.py) · [Original capture](README.md)
