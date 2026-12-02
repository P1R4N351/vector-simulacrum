# Does the photographed outline isolate a rubber-pad width error?

The canonical 44 mm optical rig projects inside the photographed silhouette along the left edge of the cube. Fitting a pinhole camera to all three visible marker outlines gave median inward distances of 4.5 px for both the upper pad and the rail below it, 8.5 px for the lower rail, and 11.5 px for the lower pad. The upper pair shares a displacement. The lower pad has a larger residual than its neighboring rail.

![Three-face marker fit and projected optical silhouette](marker-pose.png)

Gold is the projected outline of the pinned web rig, magenta is the three-face marker fit, and cyan and orange are the existing front-plane annotations. The pose fit uses straight border portions rather than treating the rounded corners as printed points. Each nominal square is 23 mm wide at 21.58 mm from the center, as in the viewer. We fit rotation, translation, a shared focal length and principal point. Pixel aspect ratio is fixed at one and distortion is unmodeled.

The observed outline was excluded from every fit. Omitting the top or side marker changes the four left-edge medians by at most 2 px relative to the three-face solution. Omitting the front marker makes the lower-pad residual 37.5 px and gives 11.9 px RMS on the withheld front border. These are alternate fits to one exposure. Crop, pose, marker placement and distortion still limit attribution to individual surfaces. The photograph does not support expanding rubber alone to explain the full discrepancy. The optical geometry is unchanged.

[Marker line residuals](marker-pose.csv) · [Silhouette residuals by material and fit](marker-silhouette.csv) · [Previously measured front-plane widths](photo-spans.md). Run `uv run --with opencv-python-headless --with scipy python marker_pose.py /path/to/Victor_cube_rig.obj` here, using the [pinned optical mesh](https://p1r4n351-vector-simulacrum.static.hf.space/robot/sdk/Victor_cube_rig.obj).
