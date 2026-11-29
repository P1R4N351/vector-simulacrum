"""Register to the settled marker, then project the frozen cube trajectories."""
from pathlib import Path
import csv
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib.pyplot as plt

root=Path(__file__).resolve().parent
K=np.array([[340.,0,209.5],[0,340.,119.5],[0,0,1.]])
uv=np.array([[245.5,102.8],[284.,102.],[288.,125.6],[246.8,126.]])
h=.0115
# Far left, far right, near right, near left as seen on the upper face.
marker=np.array([[-h,h,.02215],[h,h,.02215],[h,-h,.02215],[-h,-h,.02215]])

rows=[]
matches=[]
for name in ("rot","mid"):
    a=np.loadtxt(root/f"project-{name}-pose.csv",delimiter=",",skiprows=1)
    for wx,wy in np.unique(a[:,:2],axis=0):
        traj=a[(a[:,0]==wx)&(a[:,1]==wy)]
        assert np.array_equal(traj[:,2],np.arange(0,501,5))
        pos=traj[:,3:6]
        rot=Rotation.from_quat(traj[:,[7,8,9,6]]).as_matrix()
        for quadrant in range(4):
            corners=np.roll(marker,quadrant,axis=0)
            world=corners @ rot.transpose(0,2,1) + pos[:,None,:]
            # Fix a common relative origin for better conditioning.
            world-=pos[-1]
            for depth_adjust in (-1,0,1):
                observed=uv.copy()
                observed[:2,1]-=depth_adjust
                observed[2:,1]+=depth_adjust
                ok,r,t=cv2.solvePnP(world[-1],observed,K,None,flags=cv2.SOLVEPNP_ITERATIVE)
                assert ok
                cam=world@cv2.Rodrigues(r)[0].T+t.ravel()
                assert cam[:,:,2].min()>0
                xy=cam@K.T
                xy=xy[:,:,:2]/xy[:,:,2:]
                rms=np.sqrt(np.mean(np.sum((xy[-1]-observed)**2,axis=1)))
                edges=xy[:,[1,2]]-xy[:,[0,3]]
                angles=np.degrees(np.unwrap(np.arctan2(edges[:,:,1],edges[:,:,0]),axis=0))
                for j in range(33):
                    mid=angles[j+16]-angles[j]
                    end=angles[j+32]-angles[j]
                    if depth_adjust==0 and 7<=mid[1]<=9.5 and 7<=end[0]<=10.5 and 7<=end[1]<=8.5:
                        matches.append((wx,wy,quadrant,j,xy[[j,j+32]].copy()))
                    rows.append([wx,wy,quadrant,depth_adjust,int(traj[j,2]),rms,*mid,*end,*(xy[j+32].mean(axis=0)-xy[j].mean(axis=0))])
with (root/"projection.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["wx","wy","quarter_turn","depth_adjust_px","first_frame_ms","settled_corner_rms_px","top_80","bottom_80","top_160","bottom_160","center_dx_px","center_dy_px"])
    w.writerows(rows)
a=np.array(rows)
fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout="constrained",sharey=True)
for ax,wx in zip(axes,(0,-3)):
    for k in range(4):
        s=a[(a[:,0]==wx)&(a[:,1]==0)&(a[:,2]==k)&(a[:,3]==0)]
        ax.plot(s[:,4],s[:,9],label=f"{90*k}°")
    ax.axhspan(7,8.5,color="gray",alpha=.23,label="Recorded range")
    ax.set(title=f"Initial X rotation {wx} rad/s",xlabel="Assumed time of first separated frame after release (ms)")
axes[0].set_ylabel("Lower marker edge change over 160 ms (°)")
axes[1].legend(ncol=2,fontsize=8)
fig.savefig(root/"projection.png",dpi=160)
for wx in (0,-3):
    s=a[(a[:,0]==wx)&(a[:,1]==0)&(a[:,3]==0)]
    for k in range(4):
        sub=s[s[:,2]==k]
        match=sub[(sub[:,7]>=7)&(sub[:,7]<=9.5)&(sub[:,8]>=7)&(sub[:,8]<=10.5)&(sub[:,9]>=7)&(sub[:,9]<=8.5)]
        print(wx,k,"first",sub[0,8:10].round(1),"matches",match[:,4])
print("corner rms",a[:,5].min(),a[:,5].max())

# Overlay the angle-compatible nominal projections on the physical frames.
import runpy
frames = runpy.run_path(str(root.parent / "set_down.py"))["frames"]
fig, axes = plt.subplots(len(matches),2,figsize=(8,3.2*len(matches)),squeeze=False,layout="constrained")
for ax_pair,(wx,wy,k,j,points) in zip(axes,matches):
    for ax,frame,corners in zip(ax_pair,(352,354),points):
        ax.imshow(frames[frame][:,:,::-1])
        poly=np.vstack([corners,corners[0]])
        ax.plot(*poly.T,color="#ffae30",lw=1.3)
        ax.set(xlim=(222,305),ylim=(146,77),title=f"Frame {frame} · ω=({wx:g}, {wy:g}) rad/s · offset {j*5} ms")
        ax.axis("off")
fig.savefig(root/"overlay.jpg",dpi=150)
