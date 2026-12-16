import json,numpy as np,sys
from pathlib import Path
from mathutils import Vector
P=Path(__file__).resolve().parent;ROOT=P.parents[1];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry
J=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));A=np.load(P/'reference-motion/snapshots.npz');PRA=np.load(P/'feet_outer_proof_meshes.npz');raw={m['id']:(np.array(A[m['vertices']],dtype=float)*1000,np.array(A[m['faces']])) for m in J['poses'][0]['meshes']};dirs=[Vector(d).normalized() for d in [(1,.371,.529),(.543,1,.231),(.265,.475,1)]]
def inside(g,point,direction):
 p=Vector(point);hits=0
 for _ in range(50):
  hit,n,i,d=g.bvh.ray_cast(p,direction,1000)
  if hit is None:return bool(hits%2)
  p=hit+direction*.001;hits+=1
 return bool(hits%2)
r={}
for parent,ids in [('ankle_left',['28','30']),('ankle_right',['110','113'])]:
 g=_Geometry(PRA[parent+'_v'],PRA[parent+'_f'],8);exposed=[];cross=[];total=0
 for rid in ids:
  rg=_Geometry(*raw[rid],8);ov=g.bvh.overlap(rg.bvh)
  if ov:cross.append(dict(robot=rid,triangle_pairs=len(ov)))
  for point in raw[rid][0]:
   total+=1
   if inside(g,point,dirs[0]):continue
   if sum(inside(g,point,d) for d in dirs)>1:continue
   exposed.append(dict(robot=rid,point_mm=point.tolist(),distance_mm=g.bvh.find_nearest(Vector(point))[3]))
 r[parent]=dict(total_vertices=total,exposed_count=len(exposed),exposed=exposed,crossings=cross);print(parent,r[parent],flush=True)
json.dump(r,open(P/'feet_outer_proof.json','w'),indent=2)
