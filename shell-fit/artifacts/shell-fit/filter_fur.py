from pathlib import Path
import json,struct,numpy as np
from mathutils.bvhtree import BVHTree
P=Path(__file__).parent;root=P.parents[1];assembly=root/'shark_duck_plush_v2/assembly'
frames=json.loads((P/'reference-motion/frames.json').read_text())[0]
cfg=json.loads((assembly/'shark-shell-reference.json').read_text(encoding='utf-8'))
transforms={'trunk_base':json.loads((P/'torso_final_transform.json').read_text()),'jaw_soft':json.loads((P/'head_final_transform.json').read_text())}
support={};out={};records=[]
for fn in ['head_final_meshes','torso_final_meshes']:
 d=json.loads((P/(fn+'.json')).read_text(encoding='utf-8'));a=np.load(P/d['arrays_file'])
 for m in d['meshes']:support.setdefault(m['parent'],[]).append(BVHTree.FromPolygons(a[m['vertices']].tolist(),a[m['faces']].tolist(),all_triangles=True))
dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
for part in cfg['parts']:
 if part.get('shell_layer')!='fur':continue
 path=assembly/part['mesh_file'];raw=path.read_bytes();tri=np.frombuffer(raw,dtype=dtype,offset=84)['vertices'].astype(float)
 assert len(tri)%14==0
 lo=tri.min((0,1));hi=tri.max((0,1));tri=(tri-(lo+hi)/2)/(hi-lo)*np.array(part['size_mm'])/1000+np.array(part['pos_mm'])/1000
 fr=frames[part['parent']];tr=transforms[part['parent']];tri=(tri@np.array(fr['rotation']).T+np.array(fr['pos']))*tr['scale']+np.array(tr['translation_mm'])/1000
 strands=tri.reshape(-1,14,3,3);roots=(strands[:,0,0]+strands[:,0,1]+strands[:,2,1])/3
 keep=[]
 for point in roots:keep.append(min(tree.find_nearest(point)[3] for tree in support[part['parent']])<.001)
 kept=strands[np.array(keep)].reshape(-1,3,3);v=kept.reshape(-1,3);f=np.arange(len(v)).reshape(-1,3);key='fur_'+part['id'];out[key+'_v']=v;out[key+'_f']=f
 records.append(dict(id=part['id'],name=part['name'],parent=part['parent'],vertices=key+'_v',faces=key+'_f',source_strands=len(roots),retained_strands=sum(keep)))
 print(part['id'],len(roots),'->',sum(keep),flush=True)
np.savez_compressed(P/'fur_fitted.npz',**out)
(P/'fur_fitted.json').write_text(json.dumps(dict(arrays_file='fur_fitted.npz',units='metres',meshes=records,method='Retain complete sampled strands only when their root is within 1mm of final non-fur material.'),ensure_ascii=False,indent=2),encoding='utf-8')
