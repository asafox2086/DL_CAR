"""Offline photo comparison. Requires numpy and opencv-python with SIFT.
Two independent planar fits to visible foam textures. Results use a common 3669px
width. They are image displacements only. No metric calibration or motor command.
"""
from pathlib import Path
import cv2 as cv,numpy as np,json
folder=Path(__file__).resolve().parent
paths=[folder/'jaw_4007.jpg',folder/'jaw_3983.jpg']
cv.setRNGSeed(12)
r=4096/3669
def match_roi(path,idx):
    a=cv.imdecode(np.fromfile(path,np.uint8),0)
    x,y=np.rint(np.array([[1500,650],[1250,480]])[idx]*r).astype(int)
    im=a[y:y+1400,x:x+1350]
    s=cv.SIFT_create(contrastThreshold=.008)
    kp,d=s.detectAndCompute(im,None)
    return np.array([np.array(k.pt)+[x,y] for k in kp])/r,d
a,d=match_roi(paths[0],0)
b,e=match_roi(paths[1],1)
pairs=cv.BFMatcher().knnMatch(d,e,k=2)
def select(th):
    m=np.array([(u.queryIdx,u.trainIdx) for u,v in pairs if u.distance < th*v.distance])
    p=a[m[:,0]]; q=b[m[:,1]]
    x,y=p.T
    l=x-.21*(y-900)
    good=(y>940)&(y<1680)&(np.linalg.norm(q-p+[235,170],axis=1)<100)
    return [(p[k],q[k]) for k in [good&(l>1650)&(l<1930), good&(l>2040)&(l<2250)]]
def apply(mat,pts):
    return cv.perspectiveTransform(np.array(pts,dtype=float).reshape(-1,1,2),mat)[:,0,:]
probe=np.array([[2075,1050],[2140,1350],[2200,1630]],float)

rows=[]
for ratio in [.65,.8,.9]:
    maps=[]
    support=[]
    for p,q in select(ratio):
        h,inliers=cv.findHomography(p,q,cv.RANSAC,2)
        if h is None or int(inliers.sum())<25:raise RuntimeError('Insufficient matching detail')
        maps.append(apply(h,probe))
        support.append(int(inliers.sum()))
    rows.append(dict(ratio=ratio,inliers=support,relative_px=(maps[1]-maps[0]).round(2).tolist()))
print(json.dumps(dict(width_reference_px=3669,probe_xy=probe.tolist(),fits=rows,interpretation='Image-plane comparison only. Handheld perspective and pad deformation can change the apparent distance.'),indent=2))