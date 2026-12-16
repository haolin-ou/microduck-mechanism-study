import sys,json
from pathlib import Path
import numpy as np
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry
P=ROOT/'artifacts/shell-fit';j=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));a=np.load(P/'reference-motion/snapshots.npz');m=j['poses'][0]['meshes'];raw={x['id']:(np.array(a[x['vertices']],dtype=float)*1000,np.array(a[x['faces']])) for x in m};target=np.concatenate([raw[x][0][::8] for x in ['28','30']]);direction=Vector((1,.371,.529)).normalized()
def inside(g,p):
 p=Vector(p);hits=0
 for _ in range(40):
  hit,n,i,d=g.bvh.ray_cast(p,direction,1000)
  if hit is None:return bool(hits%2)
  p=hit+direction*0.0001;hits+=1
 return bool(hits%2)
res=[]
for s in [1.1,1.15,1.2,1.25,1.3,1.35,1.4]:
 for cx in [4,8,12]:
  for cy in [44,46,48,50,52,54]:
   t=np.array([cx-s*7.6,cy-s*42,.5-s*3]);gs=[_Geometry(raw[i][0]*s+t,raw[i][1],8) for i in ['33','35']]
   exposed=[p for p in target if not any(inside(g,p) for g in gs)]
   r=dict(scale=s,translation_mm=t.tolist(),target_samples=len(target),exposed_samples=len(exposed));res.append(r)
 print('s',s,'best',sorted(res,key=lambda x:x['exposed_samples'])[:3],flush=True)
json.dump(sorted(res,key=lambda x:(x['exposed_samples'],x['scale'])),open(P/'feet_outer_coverage_scan.json','w'),indent=2)
