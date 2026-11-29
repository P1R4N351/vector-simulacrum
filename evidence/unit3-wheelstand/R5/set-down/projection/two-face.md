# Second-face check of the pickup camera registration

The previous settled top-face fit missed the two visible lower corners on the front glyph by **5.37 and 3.90 pixels**. Its 0.25 pixel residual on the top glyph underestimated the error elsewhere on the cube. With both front corners included, omitting each point in turn gives front-corner errors of **2.23 and 0.51 pixels**. Across all six omitted points the errors span 0.51–2.54 pixels.

![Measured and projected upper and lower corners on the settled cube](registration.jpg)

The rightward travel mismatch persists when the front face constrains the camera. The real upper marker moved approximately **10 px right and 6 px down** in the 160 ms after the first visible fork gap. Three simulated releases match the previously measured angle bounds at the nominal two-face registration:

| Initial cube rotation | First separated frame after simulated release | Predicted marker travel, right / down |
|---|---:|---:|
| −4 rad/s about X | 20 ms | +3.55 / −16.39 px |
| +2 rad/s about Y | 135 ms | +15.99 / +3.67 px |
| +4 rad/s about Y | 100 ms | +16.93 / +3.78 px |

The +2 rad/s Y case passes the angle bounds at the same 135 ms offset under all three top-border perturbations with the two-face registration. In the previous top-only registration, the inward perturbation excluded that case. The +4 rad/s Y case passes at each perturbation as well, with a 5 ms offset change. Neither positive Y case reproduces the observed marker travel at nominal registration. The zero-spin and shelf-selected −3 rad/s X releases still miss the nominal angular sequence.

The front glyph's upper edge is obscured by a light. We use only the two rounded lower corners, manually localized on frame 354. Both are on the near face of the cube. The model uses the canonical vision geometry (23 mm square, front marker center 22.1 mm from the cube center). Residuals include corner localization, physical marker placement, lens rectification and pose error. The camera and cube axes are registered at the terminal pose. This does not resolve the event's absolute yaw, acceleration acquisition time or exact release time. The comparison uses the same ten frozen trajectories and angle criteria as the [original replay](README.md).

[Corner predictions and leave-one-out errors](registration.csv) · [Passing replay configurations](two-face-matches.csv) · [Reproduce with python two_face.py](two_face.py)
