## Workshop dock at rest, November 29

114 fresh ZED 2 stereo pairs over 7.539 seconds. The workshop robot was visible on its dock. The pod returned no route to either workshop robot, so this is an optical observation without SDK telemetry. Full pairs and receipt times are retained on the camera host under ~/vector-zed-nov27/passive-n29-yaw.

Rectified each camera at 1280 × 720 with the installed ZED calibration. Left crop starts at x=630, right at x=330, both at y=130. In each 330 px square crop the robot region [y=62:240, x=65:300] was converted to float32 grayscale. OpenCV phaseCorrelate compared each region with the first using a Hann window. The 95th percentile of the apparent displacement magnitude was 0.085 px left and 0.113 px right. This describes whole-region registration scatter in a stationary scene. It does not establish metric or individual landmark accuracy.

[Stereo view](stereo.jpg) · [Per-frame shifts and correlation response](jitter.csv)
