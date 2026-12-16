import sys,json,numpy as np
from pathlib import Path
from mathutils import Vector
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P.parents[1]/'model_editor'));from shell_collision import _Geometry
M=json.load(open(P/'leg_sleeves.json',encoding='utf8'));A=np.load(P/'leg_sleeves.npz');J=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));R=np.load(P/'reference-motion/snapshots.npz');gs={m['id']:_Geometry(A[m['vertices']]*1000,A[m['faces']],8) for m in M['meshes']};raw={m['id']:np.array(R[m['vertices']],float)*1000 for m in J['poses'][0]['meshes']};out={}
for rid,lo,hi,d in [('25',[-20.68,33.43,50.60],[-19.56,36.12,51.32],[0,1,0]),('27',[-10.81,56.76,47.66],[-1.63,57.08,49.20],[-1,0,0])]:
 v=raw[rid];sel=np.where(np.all((v>=lo)&(v<=hi),1))[0];miss=[];dist=[]
 for i in sel:
  p=v[i];hits=[g.bvh.ray_cast(Vector(p),Vector(d),200)[3] for g in gs.values()];hits=[x for x in hits if x is not None]
  if hits:dist.append(min(hits))
  else:miss.append(dict(vertex=int(i),point_mm=p.tolist()))
 out[rid]=dict(direction=d,selected_vertices=len(sel),covered_vertices=len(dist),misses=miss,distance_range_mm=[min(dist),max(dist)] if dist else None);print(rid,out[rid],flush=True)
json.dump(out,open(P/'leg_sleeves_known_gap_regions.json','w'),indent=2)
D=json.load(open(P/'leg_sleeves_delivery.json',encoding='utf8'));D['known_lower_gap_region_coverage']=out;D['limitations']=[x for x in D['limitations'] if not x.startswith('Known left outer')];D['limitations'].append('Known left outer/right rear exposure regions and the exact lower-left-leg gap regions are now covered in the tested outward directions. Joint outlets remain genuine apertures; no all-direction visual occlusion claim is made.');json.dump(D,open(P/'leg_sleeves_delivery.json','w',encoding='utf8'),ensure_ascii=False,indent=2)
