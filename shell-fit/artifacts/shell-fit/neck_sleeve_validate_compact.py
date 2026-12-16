import json,sys,bpy
import numpy as np
from pathlib import Path
from mathutils import Vector
from mathutils.bvhtree import BVHTree
P=Path(__file__).resolve().parent; d=json.loads((P/'reference-motion/snapshots.json').read_text(encoding='utf-8')); a=np.load(P/'reference-motion'/d['arrays_file']); frames=json.loads((P/'reference-motion/frames.json').read_text(encoding='utf-8')); meta=json.loads((P/'neck_sleeve_compact.json').read_text(encoding='utf-8')); sa=np.load(P/meta['arrays_file']); part=meta['parts'][0]; v=sa[part['vertices']]; f=sa[part['faces']]; nt=json.loads((P/'neck_sleeve_mount_transforms.json').read_text(encoding='utf-8'))
heads=json.loads((P/'head_final_meshes.json').read_text(encoding='utf-8')); ha=np.load(P/heads['arrays_file']); bodies=json.loads((P/'torso_before_seams.json').read_text(encoding='utf-8')); ba=np.load(P/'torso_before_seams.npz')
def bvh(v,f): return BVHTree.FromPolygons(v.tolist(),f.tolist(),all_triangles=True,epsilon=0.0)
def pose_shell(v,i,parent):
 b=frames[0][parent]; c=frames[i][parent]; return (v-np.array(b['pos']))@np.array(b['rotation'])@np.array(c['rotation']).T+np.array(c['pos'])
def overlap(v1,v2): return np.all(v1.min(0)<=v2.max(0)) and np.all(v1.max(0)>=v2.min(0))
results=[]; directions=[Vector((1,0,0)),Vector((-1,0,0)),Vector((0,1,0)),Vector((0,-1,0))]
for i,pose in enumerate(d['poses']):
 tr=nt[i]; sv=v@np.array(tr['row_rotation'])+np.array(tr['translation_m']); sb=bvh(sv,f); robotcross=[]; shellcross=[]; envv=[]; envf=[]; count=0
 for m in pose['meshes']:
  if m['kind']!='robot': continue
  rv=a[m['vertices']]; rf=a[m['faces']]
  if overlap(sv,rv):
   pairs=sb.overlap(bvh(rv,rf))
   if pairs: robotcross.append(dict(id=m['id'],name=m['name'],triangle_pairs=len(pairs)))
 for md,ar in [(heads,ha),(bodies,ba)]:
  for m in md['meshes']:
   ev=pose_shell(ar[m['vertices']],i,m['parent']); ef=ar[m['faces']]; envv.append(ev); envf.append(ef+count); count+=len(ev)
   if overlap(sv,ev):
    pairs=sb.overlap(bvh(ev,ef))
    if pairs: shellcross.append(dict(id=m['id'],name=m['name'],triangle_pairs=len(pairs)))
 eb=bvh(np.concatenate(envv),np.concatenate(envf)); tested=0; before=0; remaining=0; rempoints=[]; examples=[]
 for m in pose['meshes']:
  if m['kind']!='robot' or m['parent']!='neck': continue
  rv=a[m['vertices']]
  # Full vertices, no sampling: directional coverage of all neck surfaces.
  for point in rv:
   tested+=1
   for di,direction in enumerate(directions):
    hit=eb.ray_cast(Vector(point),direction)[0]
    if hit is not None: continue
    before+=1; hit=sb.ray_cast(Vector(point),direction)[0]
    if hit is None:
     remaining+=1
     if len(rempoints)<24: rempoints.append(dict(point_mm=(point*1000).tolist(),direction=di,robot_id=m['id']))
    elif len(examples)<4: examples.append(dict(point_mm=(point*1000).tolist(),direction=di))
 result=dict(pose=i,name=pose['name'],robot_crossing_pairs=robotcross,neighbor_shell_crossing_pairs=shellcross,neck_vertices_tested=tested,uncovered_direction_rays_before=before,uncovered_direction_rays_after=remaining,remaining_examples=rempoints,covered_examples=examples); results.append(result); print(i,'robotcross',len(robotcross),'shellcross',len(shellcross),'rays',before,'->',remaining,flush=True)
summary=dict(robot_crossing_pairs=sum(len(x['robot_crossing_pairs']) for x in results),neighbor_shell_crossing_pairs=sum(len(x['neighbor_shell_crossing_pairs']) for x in results),uncovered_direction_rays_before=sum(x['uncovered_direction_rays_before'] for x in results),uncovered_direction_rays_after=sum(x['uncovered_direction_rays_after'] for x in results))
(P/'neck_sleeve_compact_validation.json').write_text(json.dumps(dict(summary=summary,poses=results,method='Exact Blender BVH triangle intersections. Coverage casts +/-X and +/-Y rays from every neck robot vertex; directional checks are evidence of occlusion, not all-angle continuous coverage certification.'),ensure_ascii=False,indent=2),encoding='utf-8')
bpy.ops.object.select_all(action='SELECT'); bpy.ops.object.delete(use_global=False); me=bpy.data.meshes.new('neck_sleeve'); me.from_pydata(v.tolist(),[],f.tolist()); me.update(); ob=bpy.data.objects.new('Neck sleeve - mount neck',me); bpy.context.collection.objects.link(ob); mat=bpy.data.materials.new('Cream flexible sleeve'); mat.diffuse_color=(0.827,0.686,0.396,1.0); me.materials.append(mat); bpy.ops.wm.save_as_mainfile(filepath=str(P/'neck_sleeve_compact_geometry.blend')); print(summary,flush=True)


