"""Plot the printed crossbar at y=0 against the firmware's stock front datum."""
from pathlib import Path
import sys
import hashlib
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from simulacrum import params, printed_parts

data = Path(sys.argv[1]).read_bytes()
assert hashlib.sha256(data).hexdigest() == printed_parts.PARTS['fork:dauler']['files']['fork'][1]
v = params.values(params.load(model='vector_2'))
tri = printed_parts.fork_in_wrist(v, printed_parts.read_stl(data))
tri[:, :, :2] *= -1
segments = []
for poly in tri:
    cross = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        if (a[1] > 0) != (b[1] > 0):
            cross.append((a - a[1]/(b[1]-a[1])*(b-a))[[0, 2]])
    if len(cross) == 2:
        segments.append(cross)
segments = np.array(segments)
front = segments[:, :, 0].max()
shift = v['lift_front_wrt_wrist_mm'] - front
fig, ax = plt.subplots(figsize=(6, 4), layout='constrained')
for dx, color, label in [(0, 'tab:blue', 'Forward teeth, rotated about wrist'),
                         (shift, 'tab:orange', 'Aligned to stock crossbar front')]:
    ax.add_collection(LineCollection(segments+[dx,0], colors=color, linewidths=2, label=label))
ax.axvline(v['lift_front_wrt_wrist_mm'],ls=':',color='black',label='Stock front datum')
ax.autoscale(); ax.set_aspect('equal')
ax.set(xlabel='Forward from wrist (mm)',ylabel='Height from wrist (mm)',title='Printed crossbar at the robot centreline')
fig.legend(loc='outside right center',fontsize=8)
fig.savefig(Path(__file__).with_name('wrist-section.png'), dpi=150)
print(front,shift)
