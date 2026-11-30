"""Use one camera clock for red corner travel and upper marker angles."""
import csv
import gzip
from pathlib import Path
import cv2
import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation

here = Path(__file__).resolve().parent
p = here/"projection"
K = np.array([[340.,0,209.5],[0,340.,119.5],[0,0,1.]])
obj = np.array([[-11.5,11.5,22.15],[11.5,11.5,22.15],[11.5,-11.5,22.15],
                [-11.5,-11.5,22.15],[-11.5,-22.1,-11.5],[11.5,-22.1,-11.5]])/1000
uv = np.array([[245.5,102.8],[284,102],[288,125.6],[246.8,126],[250.4,177],[287.1,177.5]])
ok,r,t=cv2.solvePnP(obj,uv,K,None,flags=cv2.SOLVEPNP_SQPNP)
assert ok
r,t=cv2.solvePnPRefineLM(obj,uv,K,None,r,t)
R=cv2.Rodrigues(r)[0]
origin=-R.T@t.ravel()
dots=np.genfromtxt(here/"red-light.csv",delimiter=",",names=True)
poses=np.vstack([np.loadtxt(p/f"project-{name}-pose.csv",delimiter=",",skiprows=1) for name in ("rot","mid")])
def project(world):
    cam=(world@R.T+t.ravel())@K.T
    assert np.min(cam[...,2])>0
    return cam[...,:2]/cam[...,2:]

records=[]
eligible=set()
for wx,wy in np.unique(poses[:,:2],axis=0):
    seq=poses[(poses[:,0]==wx)&(poses[:,1]==wy)]
    rot=Rotation.from_quat(seq[:,[7,8,9,6]]).as_matrix()
    pos=seq[:,3:6]-seq[-1,3:6]
    for k in range(4):
        rz=Rotation.from_euler("z",90*k,degrees=True).as_matrix()
        def trajectory(body):
            world=(body@rz.T)@rot.transpose(0,2,1)+pos[:,None,:]
            return project(world@rot[-1]@rz)
        xy=trajectory(obj[:4])
        edge=xy[:,[1,2]]-xy[:,[0,3]]
        angles=np.rad2deg(np.unwrap(np.arctan2(edge[:,:,1],edge[:,:,0]),axis=0))
        for cut in (55,75):
            d=dots[dots["color_threshold"]==cut]
            real=np.column_stack([d["x_px"],d["y_px"]])
            end=np.median(real[(d["frame"]>=354)&(d["frame"]<=357)],axis=0)
            ray=R.T@np.linalg.solve(K,np.r_[end,1.])
            for depth in (0,2,4):
                point=origin+ray*((.02215-depth/1000-origin[2])/ray[2])
                pixels=trajectory(point[None,:])[:,0]
                np.testing.assert_allclose(pixels[-1],end)
                for j in range(33):
                    m=angles[j+16]-angles[j]
                    e=angles[j+32]-angles[j]
                    passed=7<=m[1]<=9.5 and 7<=e[0]<=10.5 and 7<=e[1]<=8.5
                    if passed: eligible.add((wx,wy,k,j*5))
                    errors=[np.linalg.norm(pixels[j+di]-real[d["frame"]==frame][0]) for di,frame in [(0,352),(16,353)]]
                    records.append([wx,wy,k,cut,depth,5*j,*errors,m[1],*e,int(passed)])
previous=np.genfromtxt(p/"two-face-matches.csv",delimiter=",",names=True,dtype=None,encoding="utf-8")
assert eligible=={(f["wx"],f["wy"],f["quadrant"],f["offset_ms"]) for f in previous if f["fit"]=="both" and f["depth_adjust_px"]==0}
a=np.array(records)
fig,axs=plt.subplots(1,len(eligible),figsize=(12,4),layout="constrained",sharey=True)
for ax,(wx,wy,k,time) in zip(axs,sorted(eligible)):
    sub=a[(a[:,0]==wx)&(a[:,1]==wy)&(a[:,2]==k)]
    for i,label in [(6,"Frame 352"),(7,"Frame 353")]:
        values=sub[:,i].reshape(6,33)
        ax.fill_between(np.arange(33)*5,values.min(0),values.max(0),alpha=.25)
        ax.plot(np.arange(33)*5,np.median(values,axis=0),label=label)
    ax.axvline(time,ls=":",color="black",label="Glyph fit")
    ax.set(title=f"Spin ({wx:g}, {wy:g}) rad/s",xlabel="Release offset (ms)")
    print(wx,wy,"glyph",time,"errors",sub[sub[:,5]==time,6:8].min(0),sub[sub[:,5]==time,6:8].max(0))
    best=sub[np.argmin(sub[:,6])]
    print("best frame 352",best)
axs[0].set_ylabel("LED position error (px)")
axs[0].legend(fontsize=8)
fig.savefig(here/"corner-timing.png",dpi=150)
with gzip.open(here/"corner-timing.csv.gz","wt",newline="") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow("wx wy quarter_turn threshold depth_mm offset_ms error352_px error353_px lower80_deg upper160_deg lower160_deg glyph_match".split())
    w.writerows(records)
