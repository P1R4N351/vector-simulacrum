"""Measure image-plane motion and visible silhouette clearance during the recorded set-down."""
import csv
import json
from pathlib import Path
import subprocess

import cv2
import matplotlib.pyplot as plt
import numpy as np

here=Path(__file__).resolve().parent
video=here.parent/"carry.mp4"
with (here.parent/"video-registration.csv").open() as f:
    registration=list(csv.DictReader(f))
times=json.loads(subprocess.check_output(["ffprobe","-v","error","-select_streams","v:0","-show_entries",
    "frame=best_effort_timestamp_time","-of","json",str(video)]))["frames"]
pts=np.array([float(r["best_effort_timestamp_time"]) for r in times])
times=pts+np.interp(pts,[float(r["video_s"]) for r in registration],[float(r["offset_s"]) for r in registration])
camera=np.array([[249.2,0,480],[0,249.2,270],[0,0,1]])
rect=np.array([[340.,0,209.5],[0,340.,119.5],[0,0,1]])
rot=cv2.Rodrigues(np.radians([24.,0,0]))[0]@cv2.Rodrigues(np.radians([0,49.,0]))[0]
maps=cv2.fisheye.initUndistortRectifyMap(camera,np.zeros(4),rot,rect,(420,240),cv2.CV_32FC1)
cap=cv2.VideoCapture(str(video))
frames={}
rows=[]
with (here/"silhouette.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n");w.writerow(("frame","sec","row_y","green_threshold","left_x","right_x","width_px"))
    for i in range(360):
        ok,img=cap.read()
        assert ok
        if i<344: continue
        a=cv2.bilateralFilter(cv2.remap(img,*maps,cv2.INTER_LINEAR),5,18,18)
        a=cv2.addWeighted(a,1.25,cv2.GaussianBlur(a,(0,0),1),-.25,0)
        frames[i]=a
        # Isolate the red top-corner light. Saturation in green/blue lights is excluded.
        b,g,r=a.astype(float).transpose(2,0,1)
        for cut in (55,75,95):
            mask=(r>150)&(r-g>cut)&(r-b>cut)
            mask[:20]=False; mask[160:]=False; mask[:,:205]=False; mask[:,370:]=False
            y,x=np.where(mask)
            if len(y)>=5:
                rows.append([i,times[i],cut,len(x),np.mean(x),np.mean(y)])
        if i<352: continue  # earlier blurred edges cannot separate the silhouettes reliably
        for y in range(138,151):
            for threshold in (175,200,225):
                line=g[y,:]
                assert line[319]>=threshold
                lo=319;hi=319
                while lo>280 and line[lo-1]>=threshold:lo-=1
                while hi<350 and line[hi+1]>=threshold:hi+=1
                assert lo>280 and hi<350
                w.writerow([i,times[i],y,threshold,lo,hi,hi-lo+1])
cap.release()
with (here/"red-light.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n");w.writerow(("frame","sec","color_threshold","area_px","x_px","y_px"));w.writerows(rows)
fig,axes=plt.subplots(2,3,figsize=(11,5.5),layout="constrained")
for ax,i,title in zip(axes.flat,[349,350,351,352,353,354],
        ["Carried","Descent blur","Descent blur","Visible gap","Cube settling","Settled pose"]):
    ax.imshow(frames[i][:,:,::-1])
    if i>=352: ax.plot([318,318],[138,150],color="yellow",lw=1)
    ax.set(xlim=(195,419),ylim=(209,12),title=f"{title} · {times[i]:.3f} s")
    ax.axis("off")
fig.savefig(here/"set-down.jpg",dpi=155)

# Track a fork opening relative to the first clearly separated view; check a fixed shelf fastener too.
gray={i:cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for i,im in frames.items()}
with (here/"landmarks.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(("frame","sec","landmark","dx_px","dy_px","correlation"))
    for i in range(352,360):
        for name,x,y in (("fork opening",346,151),("fixed fastener",96,81)):
            ref=gray[352][y-10:y+11,x-10:x+11]
            match=cv2.matchTemplate(gray[i][y-18:y+19,x-18:x+19],ref,cv2.TM_CCOEFF_NORMED)
            _,score,_,(u,v)=cv2.minMaxLoc(match)
            assert 0<u<16 and 0<v<16
            w.writerow((i,times[i],name,u-8,v-8,score))
