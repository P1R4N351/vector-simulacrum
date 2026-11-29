# Projecting the pickup release onto the physical marker

Both the zero-spin replay and the shelf-selected −3 rad/s X replay missed the recorded angular trajectory across all four marker correspondences and 33 tested time offsets at the nominal camera registration. Two other settings passed all three angle bounds. Their image-plane translations distinguish them.

| Initial rotation in cube axes | Offset of frame 352 from simulated release | Top / bottom change by 160 ms | Marker center displacement, right / down |
|---|---:|---:|---:|
| Physical R5 | unknown | +7.0° / +8.0° | approximately +10 / +6 px |
| −4 rad/s about X | 20 ms | +7.01° / +7.30° | +3.3 / −15.8 px |
| +2 rad/s about Y | 135 ms | +8.65° / +8.24° | +16.5 / +4.4 px |

![Projected simulated marker outlines on physical frames 352 and 354](overlay.jpg)

The positions in the table are differences between the mean coordinates of four marker corners. Physical centers are approximate readings from the rounded outline. The angular comparisons use the previously measured [edge fits](../rocking.md): lower edge +7–9.5° by 80 ms, upper +7–10.5° and lower +7–8.5° by 160 ms. We omit the blur-sensitive upper edge at 80 ms. Candidate selection used these angular bounds only. The +2 rad/s Y replay is the closer of the two on translation. Its 135 ms offset places terminal release near the start of the blurred descent, an assumption the footage cannot verify.

The canonical WASM run uses the recorded pickup gravity, 3 mm clearance, −150 mm/s initial world X velocity and the ten existing initial angular rates. We export the cube free joint at 5 ms steps. Each trajectory's 500 ms pose anchors the 23 mm square marker, 22.15 mm above the cube center in local Z. The rectified camera intrinsics come from the [original set-down measurement](../README.md). The outer corners of the rounded border in frame 354 were estimated in pixel coordinates. A planar pose fit registers the terminal pose to these four points under each quarter-turn correspondence. Its nominal corner RMS residual is about 0.25 px. This uses the settled outline for registration, so terminal agreement is not an independent result.

At each placement of frame 352 from 0 through 160 ms after simulated release, we compare projections 80 and 160 ms later. The search is retrospective. Moving each pair of far and near reference corners outward by one pixel retains both angular matches and admits a third (+4 rad/s Y). Moving them inward by one pixel retains neither nominal match and admits +4 rad/s Y. The single view, unknown timing, rounded corners and release-state assumptions prevent selection of a unique initial spin. This result does not support changing the cube's contact parameters.

![Zero and shelf-selected angular starts against the observed lower edge range](projection.png)

[All comparisons](projection.csv.gz) · [Projection script](project.py) · [Angular sweep poses](project-rot-pose.csv) · [Shelf-selected poses](project-mid-pose.csv)

Run python project.py here with NumPy, SciPy, OpenCV, Matplotlib and ffprobe. To regenerate the pose CSVs run browser_impact_slip.mjs pickup --rotation-sweep with VECTOR_RELEASE_POSE_CSV and VECTOR_PACKET_CSV set to output paths. Add --camera-midpoint for the −3 rad/s replay.
