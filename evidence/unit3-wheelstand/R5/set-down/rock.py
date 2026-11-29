"""Fit straight edges to the upper-face glyph in already rectified set-down frames."""
from pathlib import Path
import csv
import runpy
import cv2
import numpy as np
import matplotlib.pyplot as plt

here = Path(__file__).resolve().parent
source = runpy.run_path(str(here / "set_down.py"))
frames, times = source["frames"], source["times"]

def fit(img, cx, cy, sign, span, radius):
    # Green suppresses the red light near the upper border. Red suppresses cyan near the lower border.
    img = cv2.GaussianBlur(img, (0, 0), .8)
    x = np.arange(cx-span, cx+span+1)
    intercept = np.arange(cy-3, cy+3.01, .1)
    angle = np.arange(-22, 15.01, .25)
    y = intercept[:,None,None] + np.tan(np.radians(angle))[None,:,None]*(x-cx)
    def sample(v):
        row = np.floor(v).astype(int)
        return img[row,x]*(1-v+row) + img[row+1,x]*(v-row)
    score = (sign*(sample(y+radius)-sample(y-radius))).mean(axis=2)
    a,b = np.unravel_index(score.argmax(),score.shape)
    assert 0<a<len(intercept)-1 and 0<b<len(angle)-1, (cx,cy,span,radius,intercept[a],angle[b])
    return intercept[a],angle[b],score[a,b]

fig, axes = plt.subplots(2, 2, figsize=(9,6), layout="constrained")
records=[]
for k,i in enumerate(range(352,360)):
    im = frames[i]
    cx,top,bottom = (256,98,119) if i==352 else ((264,102,125) if i==353 else (266,103,126))
    for edge,cy,sign in [("top",top,1),("bottom",bottom,-1)]:
        for span in (10,12,14):
            for radius in (1.,1.5,2.):
                y,angle,contrast = fit(im[:,:,1 if edge=="top" else 2].astype(float),cx,cy,sign,span,radius)
                records.append([i,times[i],edge,span,radius,y,angle,contrast])
                if k<3 and span==12 and radius==1.5:
                    ax=axes.flat[k]
                    if edge=="top":
                        ax.imshow(im[:,:,::-1])
                        ax.set(xlim=(215,312),ylim=(145,78),title=f"Frame {i} · {times[i]:.3f} s")
                        ax.set_axis_off()
                    x=np.array([cx-span,cx+span])
                    ax.plot(x,y+np.tan(np.radians(angle))*(x-cx),color="orange",lw=1)
ax=axes.flat[-1]
for edge,color in [("top","tab:blue"),("bottom","tab:orange")]:
    rows=[r for r in records if r[2]==edge]
    for i in range(352,360):
        batch=[r for r in rows if r[0]==i]
        angles=[r[6] for r in batch]
        ax.plot([times[i]]*2,[min(angles),max(angles)],color=color,alpha=.7)
    central=[r for r in rows if r[3:5]==[12,1.5]]
    ax.plot([r[1] for r in central],[r[6] for r in central],'.-',label=edge,color=color)
ax.set(xlabel="Registered time (s)",ylabel="Projected edge angle (degrees)")
ax.legend()
fig.savefig(here/"rock.png",dpi=160)
with (here/"rock.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["frame","registered_s","edge","half_span_px","radius_px","intercept_y","angle_deg","contrast"])
    w.writerows(records)
