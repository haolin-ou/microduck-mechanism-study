import json,numpy as np
from pathlib import Path
from scipy.spatial import ConvexHull,HalfspaceIntersection
P=Path(__file__).resolve().parent;R=P/'reference-motion';j=json.load(open(R/'snapshots.json',encoding='utf8'));a=np.load(R/'snapshots.npz');fr=json.load(open(R/'frames.json',encoding='utf8'));arrays={};meta={}
k=np.arange(512);z=1-2*(k+.5)/512;r=np.sqrt(1-z*z);ang=k*np.pi*(3-np.sqrt(5));dirs=np.concatenate([np.c_[r*np.cos(ang),r*np.sin(ang),z],np.eye(3),-np.eye(3)])
for parent,parents in [('ankle_left',['ankle_left','leg','upper_leg_left']),('ankle_right',['ankle_right','leg_2','upper_leg_right'])]:
 pts=[];r0=np.array(fr[0][parent]['rotation']);p0=np.array(fr[0][parent]['pos'])
 for pi,pose in enumerate(j['poses']):
  rp=np.array(fr[pi][parent]['rotation']);pp=np.array(fr[pi][parent]['pos'])
  for m in pose['meshes']:
   if m['kind']=='robot' and m['parent'] in parents:
    v=np.array(a[m['vertices']],dtype=float);vr=((v-pp)@rp@r0.T+p0)*1000;pts.append(vr[vr[:,2]<75] if m['parent'].startswith('upper_leg') else vr)
 pts=np.concatenate(pts);h=ConvexHull(pts);surface=pts[h.vertices];support=np.max(surface@dirs.T,axis=0)+1.0;hs=np.c_[dirs,-support];origin=surface.mean(0);v=HalfspaceIntersection(hs,origin).intersections;h=ConvexHull(v);f=h.simplices.copy();tri=v[f];flip=np.sum(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])*h.equations[:,:3],axis=1)<0;f[flip]=f[flip][:,[0,2,1]]
 arrays[parent+'_v']=v;arrays[parent+'_f']=f;meta[parent]=dict(offset_mm=1,method='518 supporting planes of motion convex envelope, each offset outward 1 mm; conservative superset of exact offset convex hull',source_points=len(pts),vertices=len(v),faces=len(f),bounds_mm=[v.min(0).tolist(),v.max(0).tolist()],source_robot_parents=parents)
 print(parent,meta[parent])
np.savez_compressed(P/'feet_keepout.npz',**arrays);json.dump(meta,open(P/'feet_keepout.json','w',encoding='utf8'),ensure_ascii=False,indent=2)

