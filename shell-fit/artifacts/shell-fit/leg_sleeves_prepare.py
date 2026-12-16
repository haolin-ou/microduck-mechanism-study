import json,numpy as np
from pathlib import Path
from scipy.spatial import ConvexHull,HalfspaceIntersection
P=Path(__file__).resolve().parent;J=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));A=np.load(P/'reference-motion/snapshots.npz');M=J['poses'][0]['meshes'];ids={m['id']:m for m in M};arrays={};frames={};meta={'units':'mm','parents':{}}
k=np.arange(256);z=1-2*(k+.5)/256;r=np.sqrt(1-z*z);ang=k*np.pi*(3-np.sqrt(5));dirs=np.r_[np.c_[r*np.cos(ang),r*np.sin(ang),z],np.eye(3),-np.eye(3)]
def hull(v,pad):
 h=ConvexHull(v);s=v[h.vertices];hs=np.c_[dirs,-np.max(s@dirs.T,0)-pad];v=HalfspaceIntersection(hs,s.mean(0)).intersections;h=ConvexHull(v);f=h.simplices.copy();tri=v[f];flip=np.sum(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])*h.equations[:,:3],1)<0;f[flip]=f[flip][:,[0,2,1]];return v,f
for parent,pivot in [('upper_leg_left','20'),('upper_leg_right','104')]:
 v0=np.array(A[ids[pivot]['vertices']],float)*1000;anchor=v0.mean(0);X=v0-anchor;fr=[];refpts={};maxerr=0
 for pi,pose in enumerate(J['poses']):
  pm={m['id']:m for m in pose['meshes']};vp=np.array(A[pm[pivot]['vertices']],float)*1000;U,S,Vt=np.linalg.svd(X.T@(vp-vp.mean(0)));R=U@Vt
  if np.linalg.det(R)<0:U[:,-1]*=-1;R=U@Vt
  t=vp.mean(0)-anchor@R;maxerr=max(maxerr,float(np.max(np.linalg.norm(v0@R+t-vp,axis=1))));fr.append(dict(rotation_row=R.tolist(),translation_mm=t.tolist()))
  for m in pose['meshes']:
   if m['kind']=='robot':refpts.setdefault(m['id'],[]).append((np.array(A[m['vertices']],float)*1000-t)@R.T)
 frames[parent]=fr;own=np.concatenate([refpts[mid][0] for mid,m in ids.items() if m['kind']=='robot' and m['parent']==parent]);lower_ids=['25','27'] if parent=='upper_leg_left' else ['106','107'];extra=[]
 for lid in lower_ids:
  vv=np.array(A[ids[lid]['vertices']],float)*1000;sel=(vv[:,2]>=44)&(vv[:,2]<=55);extra.extend(cloud[sel] for cloud in refpts[lid])
 outer_target=np.concatenate([own,*extra]);ov,of=hull(outer_target,.8);arrays[parent+'_outer_v']=ov;arrays[parent+'_outer_f']=of;iv,iff=hull(own,.25);arrays[parent+'_inner_v']=iv;arrays[parent+'_inner_f']=iff;low=ov.min(0);high=ov.max(0);cuts=[]
 for mid,clouds in refpts.items():
  if ids[mid]['parent']==parent:continue
  pts=np.concatenate(clouds)
  if np.any(pts.min(0)>high+1) or np.any(pts.max(0)<low-1):continue
  cv,cf=hull(pts,.25);key=parent+'_cut_'+mid;arrays[key+'_v']=cv;arrays[key+'_f']=cf;cuts.append(dict(key=key,robot=mid,name=ids[mid]['name']))
 meta['parents'][parent]=dict(pivot_mesh=pivot,rigid_fit_max_error_mm=maxerr,outer_offset_mm=.8,inner_offset_mm=.25,nominal_wall_mm=.55,bounds_mm=[low.tolist(),high.tolist()],cutters=cuts);print(parent,meta['parents'][parent],flush=True)
np.savez_compressed(P/'leg_sleeves_cutters.npz',**arrays);json.dump(meta,open(P/'leg_sleeves_cutters.json','w',encoding='utf8'),ensure_ascii=False,indent=2);json.dump(frames,open(P/'leg_sleeves_frames.json','w'),indent=2)

