"""Head-only exact BVH analysis; all changes restricted to head_ artifacts."""
import json, sys, time
from pathlib import Path
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
ROOT=Path(__file__).resolve().parents[2]
P=ROOT/'artifacts/shell-fit/reference-motion'
data=json.loads((P/'snapshots.json').read_text(encoding='utf-8')); arrays=np.load(P/data['arrays_file'])
frames=json.loads((P/'frames.json').read_text(encoding='utf-8'))
SHELLS=[m for m in data['poses'][0]['meshes'] if m['kind']=='shell' and m['region']=='head']
def geom(v,f):
 edges=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]); f=f[np.linalg.norm(edges,axis=1)>1e-16]
 return {'v':v,'f':f,'bvh':BVHTree.FromPolygons(v.tolist(),f.tolist(),all_triangles=True,epsilon=0.0),'lo':v.min(0),'hi':v.max(0)}
sg={m['id']:geom(arrays[m['vertices']],arrays[m['faces']]) for m in SHELLS}
F0=frames[0]['jaw_soft']; R0=np.array(F0['rotation']); p0=np.array(F0['pos'])
def pullback(v,i):
 F=frames[i]['jaw_soft']; R=np.array(F['rotation']); p=np.array(F['pos'])
 return (v-p)@R@R0.T+p0

def representative_indices(f):
 n=int(f.max())+1; parent=list(range(n))
 def find(x):
  while parent[x]!=x:
   parent[x]=parent[parent[x]]; x=parent[x]
  return x
 for tri in f:
  root=find(int(tri[0]))
  for x in tri[1:]: parent[find(int(x))]=root
 seen={}
 for x in np.unique(f): seen.setdefault(find(int(x)),int(x))
 return list(seen.values())
reps={m['id']:representative_indices(arrays[m['faces']]) for m in data['poses'][0]['meshes'] if m['kind']=='robot'}
def inside(bvh,point):
 direction=Vector((0.829321,0.337719,0.444223)).normalized(); p=Vector(point); count=0
 for _ in range(100):
  hit,normal,index,distance=bvh.ray_cast(p,direction)
  if hit is None: return bool(count%2)
  count+=1; p=hit+direction*1e-7
 return None

def evaluate(s,t,indices,details=True):
 out=[]
 for i in indices:
  pose=data['poses'][i]; pairs=[]; containment=[]
  for m in pose['meshes']:
   if m['kind']!='robot': continue
   v=(pullback(arrays[m['vertices']],i)-t)/s; f=arrays[m['faces']]; lower=v.min(0); upper=v.max(0)
   possible=[sm for sm in SHELLS if np.all(lower<=sg[sm['id']]['hi']) and np.all(upper>=sg[sm['id']]['lo'])]
   if not possible: continue
   rg=geom(v,f)
   for sm in possible:
    shell=sg[sm['id']]; overlaps=rg['bvh'].overlap(shell['bvh'])
    if overlaps:
     contacts=[]
     for ia,ib in overlaps[::max(1,len(overlaps)//16)][:16]: contacts.append((shell['v'][shell['f'][ib]].mean(0)*s+t).tolist())
     pairs.append(dict(robot_id=m['id'],robot_name=m['name'],robot_parent=m['parent'],shell_id=sm['id'],shell_name=sm['name'],triangle_pairs=len(overlaps),contacts_reference_world_m=contacts))
   if m['parent'] in ['jaw_soft','yaw_roll_motion']:
    states=[inside(sg['68']['bvh'],v[ri]) for ri in reps[m['id']]]
    containment.append(dict(robot_id=m['id'],components=len(states),inside_face_components=sum(x is True for x in states),outside_face_components=sum(x is False for x in states),boundary_crossings=sum(x['triangle_pairs'] for x in pairs if x['robot_id']==m['id'] and x['shell_id']=='68')))
  out.append(dict(pose_index=i,name=pose['name'],crossing_pairs=len(pairs),triangle_pairs=sum(x['triangle_pairs'] for x in pairs),pairs=pairs,head_containment=containment))
  print('POSE',i,'pairs',len(pairs),'triangles',sum(x['triangle_pairs'] for x in pairs),flush=True)
 vs=np.concatenate([arrays[m['vertices']] for m in SHELLS])*s+t
 facev=arrays[next(m for m in SHELLS if m['id']=='68')['vertices']]*s+t
 return dict(scale=s,translation_mm=(t*1000).tolist(),bounds_mm=[(vs.min(0)*1000).tolist(),(vs.max(0)*1000).tolist()],face_bounds_mm=[(facev.min(0)*1000).tolist(),(facev.max(0)*1000).tolist()],poses=out,summary=dict(crossing_pairs=sum(p['crossing_pairs'] for p in out),triangle_pairs=sum(p['triangle_pairs'] for p in out)),method='Actual Blender BVHTree triangle overlap of all robot meshes versus 10 non-fur head shell meshes. Shell transformed uniformly once in reference world then follows jaw_soft frame. Containment checks one vertex per connected robot component with ray parity, combined with no face crossings.',limitations=['Discrete poses only, no continuous sweep certificate.','Crossings include internal closed face boundary; containment in closed shape is intentional hollow-shell interpretation.'])
if __name__=='__main__':
 args=sys.argv[sys.argv.index('--')+1:]; config=json.loads(Path(args[0]).read_text(encoding='utf-8'))
 if config.get('shell_meshes_file'):
  meshpath=Path(config['shell_meshes_file']); meshdata=json.loads(meshpath.read_text(encoding='utf-8')); custom=np.load(meshpath.parent/meshdata['arrays_file']); SHELLS=meshdata['meshes']; sg={m['id']:geom(custom[m['vertices']],custom[m['faces']]) for m in SHELLS}
  for m in SHELLS:
   arrays=dict(arrays) if not isinstance(arrays,dict) else arrays; arrays[m['vertices']]=custom[m['vertices']]; arrays[m['faces']]=custom[m['faces']]
 result=evaluate(config['scale'],np.array(config['translation_mm'])/1000,config.get('pose_indices',list(range(len(data['poses'])))))
 Path(args[1]).write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8'); print('OUTPUT',args[1],flush=True)

