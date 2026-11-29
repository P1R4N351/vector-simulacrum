## Loaded cube yaw acceleration

The pickup recording contains SDK pose heading and grouped cube accelerometer samples. Fit a quadratic to locally unwrapped heading in receipt time. For a candidate forward radius r, project the horizontal components −rω² and rα into the cube sensor frame. The pre-turn median fixes gravity. Only horizontal azimuth is fitted on the outward command. Apply the same rotation to the return. The 30, 50 and 70 mm radii are sensitivity cases. The score is unweighted three-axis vector RMS over packet means. Local centered derivatives use pose on both sides of each timestamp and are intended for offline replay.

At a 0.48 s differentiation window, the 50 mm case changes outward RMS from 130.32 to 128.82 mg and return RMS from 54.26 to 55.38 mg. All nine radius/window combinations worsen held-out error. Two short commands from the same pickup cannot distinguish grip motion, timing uncertainty or translational acceleration. This test provides no basis for adding the correction to the canonical sim.

[Overlay](yaw-transfer.png) · [Scores](yaw-transfer.csv) · [Reproduce](yaw_transfer.py)
