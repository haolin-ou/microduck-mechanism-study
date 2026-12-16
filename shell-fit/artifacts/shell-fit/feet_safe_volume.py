import json,numpy as np
from pathlib import Path
from scipy.spatial import HalfspaceIntersection,ConvexHull
P=Path(__file__).resolve().parent;fr=json.load(open(P/'reference-motion/frames.json'));a={}
for parent,side in [('ankle_left',1),('ankle_right',-1)]:
 hs=[];r0=np.array(fr[0][parent]['rotation']);p0=np.array(fr[0][parent]['pos'])*1000
 for pf in fr:
  rp=np.array(pf[parent]['rotation']);pp=np.array(pf[parent]['pos'])*1000;d=rp@r0.T;b=pp-d@p0
  left=np.array(pf['ankle_left']['pos'])*1000;right=np.array(pf['ankle_right']['pos'])*1000;mid=(left+right)*.5;n=left-right;n[2]=0;n=n/np.linalg.norm(n);hs.append(np.r_[-side*(n@d),1-side*np.dot(n,b-mid)])
 hs.extend([np.r_[n,-200] for n in np.r_[np.eye(3),-np.eye(3)]])
 hs.append(np.array([0,0,-1,0]))
 v=HalfspaceIntersection(np.array(hs),np.array([0,side*50,40])).intersections;h=ConvexHull(v);f=h.simplices.copy();tri=v[f];flip=np.sum(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])*h.equations[:,:3],axis=1)<0;f[flip]=f[flip][:,[0,2,1]];a[parent+'_v']=v;a[parent+'_f']=f
np.savez_compressed(P/'feet_safe_volume.npz',**a)

