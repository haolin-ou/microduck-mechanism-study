import bpy,bmesh,json,numpy as np
from pathlib import Path
from mathutils.bvhtree import BVHTree
P=Path(__file__).parent
frames=json.loads((P/'reference-motion/frames.json').read_text())
meta=json.loads((P/'torso_final_meshes.json').read_text(encoding='utf-8'));a=np.load(P/meta['arrays_file'])
base={k:a[k].copy() for k in a.files}
np.savez_compressed(P/'torso_before_seams.npz',**base)
(P/'torso_before_seams.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
def obj(name,v,f):
 me=bpy.data.meshes.new(name);me.from_pydata(v.tolist(),[],f.tolist());me.update();o=bpy.data.objects.new(name,me);bpy.context.collection.objects.link(o)
 bm=bmesh.new();bm.from_mesh(me);bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=1e-8);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me);bm.free();me.update();return o
def arrays(o):
 me=o.data;me.calc_loop_triangles();return np.array([v.co[:] for v in me.vertices]),np.array([f.vertices[:] for f in me.loop_triangles],dtype=np.int32)
def tree(v,f):return BVHTree.FromPolygons(v.tolist(),f.tolist(),all_triangles=True,epsilon=0)
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
obs={m['id']:obj(m['name'],base[m['vertices']],base[m['faces']]) for m in meta['meshes']}
cutters=[]
for fn in ['head_final_meshes','feet_fitted']:
 cm=json.loads((P/(fn+'.json')).read_text(encoding='utf-8'));ca=np.load(P/(cm.get('arrays_file') or 'feet_fitted_meshes.npz'))
 for m in cm['meshes']:
  # Only material groups with prior seam contacts.
  if m['id'] not in ['68','80','33','35','37','114','116','118']:continue
  o=obj('temporary_inflated',ca[m['vertices']],ca[m['faces']])
  # Inflate actual material, preserving its central empty cavity.
  for v in o.data.vertices:v.co+=v.normal*0.0007
  v,f=arrays(o);bpy.data.objects.remove(o,do_unlink=True)
  cutters.append((m,v,f))
log=[]
for ip,fr in enumerate(frames):
 for m,v,f in cutters:
  m0=frames[0][m['parent']];mp=fr[m['parent']];t0=frames[0]['trunk_base'];tp=fr['trunk_base']
  w=(v-np.array(m0['pos']))@np.array(m0['rotation'])@np.array(mp['rotation']).T+np.array(mp['pos'])
  w=(w-np.array(tp['pos']))@np.array(tp['rotation'])@np.array(t0['rotation']).T+np.array(t0['pos'])
  ct=None;cb=tree(w,f)
  for bid,o in obs.items():
   ov,of=arrays(o)
   if not len(ov) or np.any(ov.min(0)>w.max(0)) or np.any(w.min(0)>ov.max(0)):continue
   if not tree(ov,of).overlap(cb):continue
   if ct is None:ct=obj('actual_shell_material_'+m['id'],w,f)
   bpy.context.view_layer.objects.active=o;mod=o.modifiers.new('Local seam clearance','BOOLEAN');mod.operation='DIFFERENCE';mod.solver='EXACT';mod.object=ct;bpy.ops.object.modifier_apply(modifier=mod.name)
   log.append(dict(pose=ip,body=bid,other=m['id']));print('seam',ip,bid,m['id'],len(o.data.polygons),flush=True)
  if ct is not None:bpy.data.objects.remove(ct,do_unlink=True)
out={}
for m in meta['meshes']:
 v,f=arrays(obs[m['id']]);out[m['vertices']]=v;out[m['faces']]=f;m['output_triangles']=len(f);m['world_bounds_mm']=(np.array([v.min(0),v.max(0)])*1000).tolist()
np.savez_compressed(P/'torso_final_meshes.npz',**out)
meta['seam_method']='Local differences using actual hollow adjacent material solids inflated 0.7 mm by vertex normals. Swept solid outer envelopes are not used.'
meta['seam_operations']=log
(P/'torso_final_meshes.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
bpy.ops.wm.save_as_mainfile(filepath=str(P/'torso_final_geometry.blend'))
