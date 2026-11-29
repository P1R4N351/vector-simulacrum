# Fork and cube separation during R5 set-down

The first clear image of separation is frame 352 at 39.936 s. Bright shelf spans 19–27 pixels between the visible fork and cube across sampled rows 138–150 and three green-channel thresholds. Frame 349 still shows the cube high. Frames 350 and 351 are motion-blurred. The cube's illuminated corner moves another 6.4 pixels between frames 352 and 354 while the fork opening and shelf fastener stay at the same integer-pixel positions.

![Six successive registered frames showing the set-down](set-down.jpg)

The visible gap precedes receipt of the closely spaced low accelerometer packets by 45 ms and the peak packet by 84 ms. The 285 ms gap in Bluetooth receipts prevents ordering those sensor acquisitions against the image. Video times interpolate the two surrounding registration anchors. Exposure and transport delay remain uncalibrated. The opening is an image-plane observation. It cannot establish the instant the last hidden fork surface lost contact. The light traces a rotating corner and its displacement includes rotation.

[Full recording](../carry.mp4) · [Registration anchors](../video-registration.csv) · [Packet timing analysis](../../shelf-roll-stop/robot-at-release/README.md) · [Shelf gaps](silhouette.csv) · [Light centroid](red-light.csv) · [Landmark controls](landmarks.csv)

Run python set_down.py in this directory with ffprobe, OpenCV, NumPy and Matplotlib installed.
