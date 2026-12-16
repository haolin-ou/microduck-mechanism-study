import json,numpy as np
from pathlib import Path
from scipy.spatial import HalfspaceIntersection,ConvexHull
P=Path(__file__).resolve().parent;j=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));a=np.load(P/'reference-motion/snapshots.npz');m=j['poses'][0]['meshes'];out={};k=np.arange(512);z=1-2*(k+.5)/512;r=np.sqrt(1-z*z);ang=k*np.pi*(3-np.sqrt(5));dirs=np.concatenate([np.c_[r*np.cos(ang),r*np.sin(ang),z],np.eye(3),-np.eye(3)])
for parent,ids in [('ankle_left',['28','30']),('ankle_right',['110','113'])]:
 pts=np.concatenate([a[x['vertices']]*1000 for x in m if x['id'] in ids]);h=ConvexHull(pts);surface=pts[h.vertices];base=np.c_[dirs,-(surface@dirs.T).max(0)-2.5]
 for suffix,plane,originz in [('',[0,0,-1,11],15),('_sole',[0,0,1,-12.5],8)]:
  hs=np.r_[base,np.array([plane])];v=HalfspaceIntersection(hs,np.array([7,42 if parent=='ankle_left' else -42,originz])).intersections;h=ConvexHull(v);f=h.simplices.copy();tri=v[f];flip=np.sum(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])*h.equations[:,:3],axis=1)<0;f[flip]=f[flip][:,[0,2,1]];out[parent+suffix+'_v']=v;out[parent+suffix+'_f']=f
np.savez_compressed(P/'feet_outer_patch.npz',**out)
