import json,numpy as np,sys
from pathlib import Path
from mathutils import Vector
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P.parents[1]/'model_editor'));from shell_collision import _Geometry
J=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));A=np.load(P/'reference-motion/snapshots.npz');SM=json.load(open(P/'leg_sleeves.json',encoding='utf8'));SA=np.load(P/'leg_sleeves.npz');CA=np.load(P/'leg_sleeves_cutters.npz');geom={m['parent']:_Geometry(SA[m['vertices']]*1000,SA[m['faces']],8) for m in SM['meshes']};outer={p:_Geometry(CA[p+'_outer_v'],CA[p+'_outer_f'],8) for p in geom};groups=[('left_outer','upper_leg_left',[-39.68,62.13,50.73],[-9.21,69.1,88.57],['upper_leg_left']),('right_rear','upper_leg_right',[-39.68,-69.19,77.82],[-36.02,-64.89,89.28],['upper_leg_right']),('left_lower_band','upper_leg_left',[-100,-100,47.66],[100,100,51.32],['leg'])];report={}
for name,parent,lo,hi,parents in groups:
 selected=[];covered=0;miss=[];dist=[]
 for m in J['poses'][0]['meshes']:
  if m['kind']!='robot' or m['parent'] not in parents:continue
  v=np.array(A[m['vertices']],float)*1000;ids=np.where(np.all((v>=lo)&(v<=hi),axis=1))[0]
  for i in ids:
   p=v[i];point,n,idx,d=outer[parent].bvh.find_nearest(Vector(p));direction=(point-Vector(p)).normalized();hit,hn,hidx,hd=geom[parent].bvh.ray_cast(Vector(p),direction,float(d+.05));selected.append((m['id'],int(i)))
   if hit is not None:covered+=1;dist.append(float(hd))
   else:miss.append(dict(robot=m['id'],vertex=int(i),point_mm=p.tolist(),outer_distance_mm=d))
 report[name]=dict(selected_vertices=len(selected),covered_by_direct_shell_ray=covered,missed_vertices=len(miss),misses=miss,min_shell_hit_mm=min(dist) if dist else None,max_shell_hit_mm=max(dist) if dist else None,method='cast from known-region robot vertices toward nearest closed outer-envelope surface; final hollow sleeve material must intercept before that outer boundary')
 print(name,len(selected),covered,len(miss),flush=True)
json.dump(report,open(P/'leg_sleeves_coverage.json','w'),indent=2)
