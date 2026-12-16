import json,numpy as np,sys
from pathlib import Path
from mathutils import Vector
P=Path(__file__).resolve().parent;ROOT=P.parents[1];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry
J=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));A=np.load(P/'reference-motion/snapshots.npz');PRA=np.load(P/'feet_outer_proof_meshes.npz');FA=np.load(P/'feet_fitted_meshes.npz');FM=json.load(open(P/'feet_fitted.json',encoding='utf8'));raw={m['id']:(np.array(A[m['vertices']],dtype=float)*1000,np.array(A[m['faces']])) for m in J['poses'][0]['meshes']};report={}
for parent,ids in [('ankle_left',['28','30']),('ankle_right',['110','113'])]:
 g=_Geometry(PRA[parent+'_v'],PRA[parent+'_f'],8);gs=[_Geometry(FA[m['vertices']]*1000,FA[m['faces']],8) for m in FM['meshes'] if m['parent']==parent];pts=np.concatenate([np.r_[raw[rid][0],raw[rid][0][raw[rid][1]].mean(1)] for rid in ids]);outermin=999;fittedmin=999;outerminpt=None;lower=0
 for point in pts:
  d=g.bvh.find_nearest(Vector(point))[3]
  if d<outermin:outermin=d;outerminpt=point.tolist()
  if d<1:lower+=1
  fd=min(h.bvh.find_nearest(Vector(point))[3] for h in gs);fittedmin=min(fd,fittedmin)
 report[parent]=dict(sample_count=len(pts),sample_definition='all mechanical foot/sole vertices and every face centroid',outer_min_sampled_distance_mm=outermin,outer_closest_robot_point_mm=outerminpt,outer_samples_within_1mm=lower,fitted_min_sampled_distance_mm=fittedmin,method='nearest BVH triangles; sampled distances are upper bounds on true minimum')
 print(parent,report[parent],flush=True)
json.dump(report,open(P/'feet_clearance.json','w'),indent=2)
