import sys,json,numpy as np
from pathlib import Path
from mathutils import Vector
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P.parents[1]/'model_editor'));from shell_collision import _Geometry
M=json.load(open(P/'leg_sleeves.json',encoding='utf8'));A=np.load(P/'leg_sleeves.npz');gs={m['id']:_Geometry(A[m['vertices']]*1000,A[m['faces']],8) for m in M['meshes']}
points=[([-19.660,36,50.839],[0,1,0]),([-20.183,36.021,51.072],[0,1,0]),([-2.201,56.931,48.558],[-1,0,0]),([-2.281,56.928,48.523],[-1,0,0])];out=[]
for p,d in points:
 hits=[]
 for name,g in gs.items():
  hit,n,i,dist=g.bvh.ray_cast(Vector(p),Vector(d),200)
  if hit is not None:hits.append(dict(sleeve=name,hit_mm=list(hit),distance_mm=dist))
 out.append(dict(point_mm=p,direction=d,hits=hits));print(out[-1],flush=True)
json.dump(out,open(P/'leg_sleeves_known_gap_rays.json','w'),indent=2)
