import json,numpy as np,sys
from pathlib import Path
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P.parents[1]/'model_editor'));from shell_collision import _Geometry,_triangle_contact
A=np.load(P/'feet_outer_proof_meshes.npz');B=np.load(P/'feet_keepout.npz');r={}
for parent in ['ankle_left','ankle_right']:
 g=_Geometry(A[parent+'_v'],A[parent+'_f'],8);h=_Geometry(B[parent+'_v'],B[parent+'_f'],8);ov=g.bvh.overlap(h.bvh);pts=[]
 for i,j in ov:
  p=_triangle_contact(g.vertices[g.faces[i]],h.vertices[h.faces[j]])
  if p is not None:pts.append(p)
 pts=np.array(pts);r[parent]=dict(aperture_triangle_pairs=len(ov),contact_count=len(pts),opening_bounds_mm=[pts.min(0).tolist(),pts.max(0).tolist()]);print(parent,r[parent],flush=True)
json.dump(r,open(P/'feet_aperture.json','w'),indent=2)
