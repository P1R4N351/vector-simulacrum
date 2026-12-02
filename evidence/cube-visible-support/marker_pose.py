"""Estimate a pinhole pose from three 23 mm marker borders in the stock photo."""
from pathlib import Path
import csv
import hashlib
import sys
import cv2
import numpy as np
from scipy.optimize import least_squares

here = Path(__file__).resolve().parent
image = cv2.imread(str(here.parent/'unit3-printed-fork-contact/cube-face-photo.png'))
# Endpoints along the straight portion of each OUTER border, clockwise from top.
pixels = np.array([
 [[254,287,527,312],[527,312,532,612],[532,612,273,568],[273,568,254,287]],
 [[734,280,785,247],[798,275,792,469],[777,508,730,558],[714,527,719,320]],
 [[490,105,610,111],[641,122,598,136],[546,145,394,138],[366,126,438,110]],
],float).reshape(3,4,2,2)
h=11.5; d=21.58
corners=np.array([[[-h,-d,h],[h,-d,h],[h,-d,-h],[-h,-d,-h]],
                  [[d,-h,h],[d,h,h],[d,h,-h],[d,-h,-h]],
                  [[-h,h,d],[h,h,d],[h,-h,d],[-h,-h,d]]])
def project(points, pars):
    rot,_=cv2.Rodrigues(pars[:3])
    p=points@rot.T+pars[3:6]
    return p[:,:2]/p[:,2:]*np.exp(pars[6])+pars[7:9]
def residual(pars):
    pred=project(corners.reshape(-1,3),pars).reshape(3,4,2)
    edge=np.roll(pred,-1,axis=1)-pred
    delta=pixels-pred[:,:,None,:]
    return ((delta[:,:,:,0]*edge[:,:,None,1]-delta[:,:,:,1]*edge[:,:,None,0])/
            np.linalg.norm(edge,axis=2)[:,:,None])
# Establish an initial pose with the annotated front corners.
K=np.array([[1000.,0,525],[0,1000.,375],[0,0,1]])
ok,r,t=cv2.solvePnP(corners[0].astype(float),pixels[0,:,0].copy(),K,None)
assert ok
initial=np.r_[r.ravel(),t.ravel(),np.log(1000),525,375]
def fit(faces):
    return least_squares(lambda p: residual(p)[faces].ravel(),initial,
                         bounds=([-np.inf]*6+[np.log(350),0,0],[np.inf]*6+[np.log(5000),1050,750]),
                         max_nfev=3000).x
pars=fit([0,1,2])
obj=Path(sys.argv[1])
assert hashlib.sha256(obj.read_bytes()).hexdigest()=='32d426fe57344bf8a398ecec648b3c0232e221bb8f75a9c3b74be3ec589b6b7e'
verts=[];faces=[]
for line in obj.read_text().splitlines():
    if line.startswith('v '):verts.append(list(map(float,line.split()[1:4])))
    if line.startswith('f '):faces.append([int(w.split('/')[0])-1 for w in line.split()[1:]])
verts=np.array(verts)*1000
proj=project(verts,pars).round().astype(np.int32)
mask=np.zeros(image.shape[:2],np.uint8)
for f in faces:cv2.fillConvexPoly(mask,proj[f],255)
contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
cv2.drawContours(image,contours,-1,(20,200,255),2,cv2.LINE_AA)
for c in project(corners.reshape(-1,3),pars).reshape(3,4,2):
    cv2.polylines(image,[c.round().astype(np.int32)],True,(210,90,210),1,cv2.LINE_AA)
cv2.imwrite(str(here/'marker-pose.png'),image)
with (here/'marker-pose.csv').open('w') as stream:
    w=csv.writer(stream,lineterminator='\n')
    w.writerow(['calibration_faces','front_line_rms_px','side_line_rms_px','top_line_rms_px','focal_px','principal_x','principal_y'])
    for ids in ([0,1,2],[0,1],[0,2],[1,2]):
        p=fit(ids)
        rms=np.sqrt(np.mean(residual(p)**2,axis=(1,2)))
        w.writerow(['+'.join(['front','side','top'][i] for i in ids),*rms,np.exp(p[6]),*p[7:]])
        print(ids,rms,np.exp(p[6]),p[7:])

# Measure the image-left silhouette on the straight stretches of each pad and rail.
# The near front face and upright cube define X across the marker, Y into the cube.
raw=cv2.imread(str(here.parent/'unit3-printed-fork-contact/cube-face-photo.png'),cv2.IMREAD_GRAYSCALE)
smooth=cv2.GaussianBlur(raw,(3,3),0)
strips=[('upper pad',range(190,228)),('upper rail',range(268,290)),
        ('lower rail',range(536,556)),('lower pad',range(597,642))]
with (here/'marker-silhouette.csv').open('w') as stream:
    w=csv.writer(stream,lineterminator='\n')
    w.writerow(['calibration_faces','strip','n_rows','median_model_minus_photo_px','p10_px','p90_px'])
    for ids in ([0,1,2],[0,1],[0,2],[1,2]):
        projected=project(verts,fit(ids)).round().astype(np.int32)
        mask.fill(0)
        for face in faces: cv2.fillConvexPoly(mask,projected[face],255)
        for label,ys in strips:
            delta=[]
            for y in ys:
                # Search the isolated background-to-dark-plastic transition at the left edge.
                scan=smooth[y,110:198].astype(float)
                deriv=-np.diff(scan)
                edge=110+int(deriv.argmax())+.5
                assert deriv.max()>8
                delta.append(np.flatnonzero(mask[y])[0]-edge)
            w.writerow(['+'.join(['front','side','top'][i] for i in ids),label,len(delta),
                        np.median(delta),*np.quantile(delta,[.1,.9])])
