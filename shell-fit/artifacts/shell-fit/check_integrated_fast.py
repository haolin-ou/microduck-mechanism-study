import json,sys,time
from pathlib import Path
import numpy as np
from mathutils.bvhtree import BVHTree
P=Path(__file__).parent;meta=json.loads((P/'integrated-motion/snapshots.json').read_text(encoding='utf-8'));a=np.load(P/'integrated-motion'/meta['arrays_file'])
poses=[]
for i,pose in enumerate(meta['poses']):
 meshes=[]
 for m in pose['meshes']:
  v=a[m['vertices']];f=a[m['faces']];meshes.append(dict(m,v=v,f=f,lo=v.min(0),hi=v.max(0),bvh=BVHTree.FromPolygons(v.tolist(),f.tolist(),all_triangles=True,epsilon=0)))
 pairs=[]
 for j,b in enumerate(meshes):
  if b['kind']!='shell':continue
  for k,c in enumerate(meshes):
   if c['kind']=='shell' and (k>=j or b['parent']==c['parent']):continue
   if np.any(b['lo']>c['hi']) or np.any(c['lo']>b['hi']):continue
   intersections=b['bvh'].overlap(c['bvh'])
   if intersections:
    pairs.append(dict(a_id=c['id'],b_id=b['id'],a_name=c['name'],b_name=b['name'],kind='robot-shell' if c['kind']=='robot' else 'shell-shell',triangles=len(intersections),contact_hint_mm=(b['v'][b['f'][intersections[0][0]]].mean(0)*1000).tolist()))
 poses.append(dict(index=i,name=pose['name'],crossings=pairs));print(i,pose['name'],'robot',sum(p['kind']=='robot-shell' for p in pairs),'shell',sum(p['kind']=='shell-shell' for p in pairs),flush=True)
(P/'integrated-fast-report.json').write_text(json.dumps(dict(poses=poses,total_robot_crossings=sum(p['kind']=='robot-shell' for pose in poses for p in pose['crossings']),total_shell_crossings=sum(p['kind']=='shell-shell' for pose in poses for p in pose['crossings'])),ensure_ascii=False,indent=2),encoding='utf-8')
