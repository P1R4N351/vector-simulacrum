"""Align saved SDK receipts and shelf video PTS using the capture-host clock log."""
import csv
import json
import os
import subprocess
import sys
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np

out = Path(__file__).resolve().parent
sys.path.insert(0, str(out.parent / "unit3-wheelstand/twin-timing"))
from shelf_view import SERIALS, ShelfView

events = [json.loads(line) for line in Path(sys.argv[1]).read_text().splitlines()]
start = next(e["t"] for e in events if e.get("action") == "square pickup")
rows = []
for e in events:
    t = e["t"] - start
    if e["kind"] == "robot_state" and 0 <= t <= 7:
        d = e["data"]
        rows.append([t, d.get("left_wheel_speed_mmps", 0), d.get("right_wheel_speed_mmps", 0),
                     np.degrees(d["pose_pitch_rad"]), np.degrees(d["head_angle_rad"]),
                     np.linalg.norm([d["gyro"].get(k, 0) for k in "xyz"]), d["status"],
                     *[int(bool(d["status"] & bit)) for bit in (16384, 8, 32)]])
with (out/"fall-trace.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("receipt_rel_s left_mmps right_mmps sdk_pitch_deg head_deg gyro_norm_radps status cliff picked_up falling".split())
    w.writerows(rows)
a=np.array(rows)
first_cliff=a[a[:,7]==1][0,0]
first_fall=a[a[:,9]==1][0,0]
first_tip=a[a[:,3]<-10][0,0]
fig,axes=plt.subplots(3,1,sharex=True,figsize=(9,6.5),layout="constrained")
axes[0].plot(a[:,0],a[:,1:3],label=["Left","Right"])
axes[0].legend();axes[0].set_ylabel("Wheel speed (mm/s)")
axes[1].plot(a[:,0],a[:,3:5],label=["SDK pitch","Head angle"])
axes[1].set_ylabel("Angle (degrees)");axes[1].legend()
for i,name in enumerate(("Cliff","Picked up","Falling")):
    axes[2].step(a[:,0],a[:,7+i]+1.2*i,where="post",label=name)
axes[2].set_yticks([0.5,1.7,2.9],["Cliff","Picked up","Falling"])
axes[2].set_xlabel("Seconds after square pickup request · pod receipt time")
for ax in axes:
    ax.axvline(first_cliff,color="gray",ls=":")
    ax.set_xlim(4.0,6.25)
fig.savefig(out/"fall-trace.png",dpi=145)
folder="~/vector-live-data/dec02-replacement/"
def remote(cmd):
    return subprocess.check_output(["ssh",os.environ["CAPTURE_HOST"],cmd])
clocks=np.loadtxt(remote("cat "+folder+"clocks.csv").splitlines(),delimiter=",",skiprows=1)
offset=np.median(clocks[:,1]-clocks[:,0])
panels=[]
table=[]
for serial in SERIALS:
    src=folder+serial+".nut"
    pts=np.fromstring(remote("ffprobe -v error -select_streams v:0 -show_entries packet=pts_time -of csv=p=0 "+src).decode(),sep="\n")
    seconds=pts+offset-start
    indices=[int(np.argmin(abs(seconds-t))) for t in [first_cliff,first_tip,first_fall]]
    # Decode once and extract exactly the chosen frame indices in presentation order.
    selector="+".join(f"eq(n\\,{i})" for i in indices)
    data=remote(f'ffmpeg -nostdin -loglevel error -i {src} -vf "select={selector}" -vsync 0 -frames:v 3 -vcodec png -f image2pipe -')
    tiles=[]
    for index,part in zip(indices,data.split(b"\x89PNG\r\n\x1a\n")[1:],strict=True):
        raw=cv2.imdecode(np.frombuffer(b"\x89PNG\r\n\x1a\n"+part,np.uint8),1)
        tile=cv2.resize(ShelfView(serial,raw).apply(raw),(650,286))
        tile=cv2.copyMakeBorder(tile,26,0,0,0,cv2.BORDER_CONSTANT)
        cv2.putText(tile,f"{serial}   +{seconds[index]:.3f} s",(8,19),0,.52,(255,255,255),1,cv2.LINE_AA)
        tiles.append(tile)
        table.append([serial,index,pts[index],seconds[index]])
    panels.append(np.hstack(tiles))
cv2.imwrite(str(out/"side-frames.jpg"),np.vstack(panels))
with (out/"side-frames.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["serial","frame_index","pts_s","relative_s"]); w.writerows(table)
