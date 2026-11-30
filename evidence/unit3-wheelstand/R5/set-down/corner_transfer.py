"""Transfer the two nominal glyph angle fits to the red corner landmark."""
import csv
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib.pyplot as plt

here = Path(__file__).resolve().parent
p = here / "projection"
K = np.array([[340.,0,209.5],[0,340.,119.5],[0,0,1.]])
uv = np.array([[245.5,102.8],[284.,102.],[288.,125.6],[246.8,126.]])
marker = np.array([[-11.5,11.5,22.15],[11.5,11.5,22.15],[11.5,-11.5,22.15],[-11.5,-11.5,22.15]])/1000
poses = np.loadtxt(p/"project-rot-pose.csv",delimiter=",",skiprows=1)
fits = np.genfromtxt(p/"projection.csv.gz",delimiter=",",names=True)
fits = [f for f in fits if f["depth_adjust_px"]==0 and 7<=f["bottom_80"]<=9.5 and
        7<=f["top_160"]<=10.5 and 7<=f["bottom_160"]<=8.5]
assert len(fits)==2
dots = np.genfromtxt(here/"red-light.csv",names=True,delimiter=",")
fig, panels = plt.subplots(1,2,figsize=(9,4),sharey=True,layout="constrained")
rows=[]
for ax,f in zip(panels,fits):
    traj=poses[(poses[:,0]==f["wx"])&(poses[:,1]==f["wy"])]
    pos=traj[:,3:6]-traj[-1,3:6]
    rot=Rotation.from_quat(traj[:,[7,8,9,6]]).as_matrix()
    world=np.roll(marker,int(f["quarter_turn"]),axis=0)@rot[-1].T
    ok,r,t=cv2.solvePnP(world,uv,K,None,flags=cv2.SOLVEPNP_ITERATIVE)
    assert ok
    cam=cv2.Rodrigues(r)[0]
    for cut in (55,75):
        d=dots[dots["color_threshold"]==cut]
        xy=np.column_stack([d["x_px"],d["y_px"]])
        end=np.median(xy[(d["frame"]>=354)&(d["frame"]<=357)],axis=0)
        # Intersect the terminal pixel ray with each hypothesized emitting plane.
        cam_to_body=rot[-1].T@cam.T
        origin=-cam_to_body@t.ravel()
        ray=cam_to_body@np.linalg.solve(K,np.r_[end,1.])
        for depth in (0,2,4):
            point=origin+ray*((.02215-depth/1000-origin[2])/ray[2])
            points=((rot@point+pos)@cam.T+t.ravel())@K.T
            pixels=points[:,:2]/points[:,2:]
            assert np.linalg.norm(pixels[-1]-end)<1e-6
            frames=[]; errors=[]
            for frame,delta in [(351,-40),(352,0),(353,80),(354,160)]:
                ms=int(f["first_frame_ms"])+delta
                if ms<0: continue
                pred=pixels[ms//5]
                obs=xy[d["frame"]==frame][0]
                err=np.linalg.norm(pred-obs)
                rows.append([f["wx"],f["wy"],cut,depth,frame,ms,*obs,*pred,err])
                frames.append(frame); errors.append(err)
            ax.plot(frames,errors,"o-",alpha=.55,label=f"{cut}, {depth} mm")
    ax.set(title=f"Initial spin ({f['wx']:g}, {f['wy']:g}) rad/s",xticks=range(351,355),xlabel="Physical video frame")
panels[0].set_ylabel("Corner projection error (px)")
panels[1].legend(fontsize=7,title="Threshold, depth")
fig.savefig(here/"corner-transfer.png",dpi=160)
with (here/"corner-transfer.csv").open("w") as stream:
    w=csv.writer(stream,lineterminator="\n")
    w.writerow(["wx","wy","threshold","depth_mm","frame","sim_ms","physical_x","physical_y","sim_x","sim_y","error_px"])
    w.writerows(rows)
for f in fits:
    for frame in (351,352,353,354):
        subset=[r[-1] for r in rows if r[0]==f["wx"] and r[1]==f["wy"] and r[4]==frame]
        if subset: print(f["wx"],f["wy"],frame,min(subset),max(subset))
