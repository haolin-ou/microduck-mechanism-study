import sys,json
from pathlib import Path
import numpy as np
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry
P=ROOT/'artifacts/shell-fit';j=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));a=np.load(P/'reference-motion/snapshots.npz');m=j['poses'][0]['meshes'];raw={x['id']:(np.array(a[x['vertices']],dtype=float)*1000,np.array(a[x['faces']])) for x in m};dirs=[Vector(d).normalized() for d in [(1,.371,.529),(.543,1,.231),(.265,.475,1)]]
def inside(g,point,direction):
 p=Vector(point);hits=0
 for _ in range(50):
  hit,n,i,d=g.bvh.ray_cast(p,direction,1000)
  if hit is None:return bool(hits%2)
  p=hit+direction*.00001;hits+=1
 return bool(hits%2)
res={}
for parent,ids,sids,t in [('ankle_left',['28','30'],['33','35'],[1.36,-14.8,-4.19999]),('ankle_right',['110','113'],['114','116'],[1.36,14.8,-4.19999])]:
 gs=[_Geometry(raw[i][0]*1.4+np.array(t),raw[i][1],8) for i in sids];exposed=[];near=[];total=0
 for rid in ids:
  for point in raw[rid][0]:
   total+=1
   if any(inside(g,point,dirs[0]) for g in gs):continue
   if any(sum(inside(g,point,d) for d in dirs)>1 for g in gs):continue
   distances=[g.bvh.find_nearest(Vector(point))[3] for g in gs];exposed.append(dict(robot=rid,point_mm=point.tolist(),surface_distance_mm=min(distances)))
 res[parent]=dict(total_vertices=total,exposed_count=len(exposed),exposed=exposed);print(parent,total,len(exposed),exposed[:12],flush=True)
json.dump(res,open(P/'feet_outer_coverage_final.json','w'),indent=2)
