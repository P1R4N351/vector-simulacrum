"""Validate the settled top-face registration against two lower front marker corners."""
from pathlib import Path
import csv
import cv2
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation
import runpy

root = Path(__file__).resolve().parent
frame = runpy.run_path(str(root.parent/"set_down.py"))["frames"][354]
K = np.array([[340.,0,209.5],[0,340.,119.5],[0,0,1.]])
h=.0115
obj=np.array([[-h,h,.02215],[h,h,.02215],[h,-h,.02215],[-h,-h,.02215],
              [-h,-.0221,-h],[h,-.0221,-h]])
uv=np.array([[245.5,102.8],[284.,102.],[288.,125.6],[246.8,126.],
             [250.4,177.0],[287.1,177.5]])

def solve(indices, points):
    ok, r, t=cv2.solvePnP(obj[indices],points[indices],K,None,flags=cv2.SOLVEPNP_SQPNP)
    assert ok
    r,t=cv2.solvePnPRefineLM(obj[indices],points[indices],K,None,r,t)
    return cv2.Rodrigues(r)[0],t.ravel()

def project(coords,r,t):
    pix=(coords@r.T+t)@K.T
    assert pix[...,2].min()>0
    return pix[...,:2]/pix[...,2:]

indices=np.arange(6)
fig,axes=plt.subplots(1,2,figsize=(9,4.5),layout="constrained")
with (root/"registration.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["fit","point","used","reference_x","reference_y","predicted_x","predicted_y","error_px"])
    fits=[("top",indices[:4]),("both",indices)]+[(f"omit-{j}",indices[indices!=j]) for j in indices]
    for tag,ids in fits:
        r,t=solve(ids,uv)
        pred=project(obj,r,t)
        for j,(ref,p) in enumerate(zip(uv,pred)):
            w.writerow([tag,j,int(j in ids),*ref,*p,np.linalg.norm(p-ref)])
        if tag in ("top","both"):
            ax=axes[int(tag=="both")]
            ax.imshow(frame[:,:,::-1])
            ax.scatter(*uv.T,marker="x",color="white",label="Observed")
            ax.scatter(*pred.T,facecolors="none",edgecolors="orange",label="Projected")
            ax.set(xlim=(222,311),ylim=(195,84),title=f"{tag.capitalize()} face fit" if tag=="top" else "Two-face fit")
            ax.legend(fontsize=8)
fig.savefig(root/"registration.jpg",dpi=150)
results=[]
for mode, ids in fits[:2]:
    for adjustment in (-1,0,1):
        picks=uv.copy()
        picks[:2,1]-=adjustment
        picks[2:4,1]+=adjustment
        r,t=solve(ids,picks)
        for tag in ("mid","rot"):
            a=np.loadtxt(root/f"project-{tag}-pose.csv",delimiter=",",skiprows=1)
            for wx,wy in np.unique(a[:,:2],axis=0):
                seq=a[(a[:,0]==wx)&(a[:,1]==wy)]
                rot=Rotation.from_quat(seq[:,[7,8,9,6]]).as_matrix()
                pos=seq[:,3:6]
                for k in range(4):
                    rz=Rotation.from_euler("z",90*k,degrees=True).as_matrix()
                    # At the terminal pose express all corners in the frame used by solve().
                    face=obj[:4]@rz.T
                    world=face@rot.transpose(0,2,1)+pos[:,None,:]
                    camera_basis=(world-pos[-1])@rot[-1]@rz
                    xy=project(camera_basis,r,t)
                    edges=xy[:,[1,2]]-xy[:,[0,3]]
                    angle=np.degrees(np.unwrap(np.arctan2(edges[:,:,1],edges[:,:,0]),axis=0))
                    for j in range(33):
                        mid=angle[j+16]-angle[j]
                        end=angle[j+32]-angle[j]
                        if 7<=mid[1]<=9.5 and 7<=end[0]<=10.5 and 7<=end[1]<=8.5:
                            results.append([mode,adjustment,wx,wy,k,j*5,*mid,*end,*(xy[j+32]-xy[j]).mean(axis=0)])
with (root/"two-face-matches.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(["fit","depth_adjust_px","wx","wy","quadrant","offset_ms","top80","bottom80","top160","bottom160","dx","dy"])
    w.writerows(results)
