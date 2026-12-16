"""Apply real solid difference operations and preserve all material groups."""
import bpy,bmesh,json,sys,struct
import numpy as np
from pathlib import Path
P=Path(__file__).resolve().parent
ref=json.loads((P/'reference-motion/snapshots.json').read_text(encoding='utf-8')); a=np.load(P/'reference-motion'/ref['arrays_file']); cfg=json.loads((P/'torso_final_transform.json').read_text(encoding='utf-8')); s=cfg['scale']; t=np.array(cfg['translation_mm'])/1000
cutmeta=json.loads((P/'torso_joint_cutters.json').read_text(encoding='utf-8')); ca=np.load(P/cutmeta['arrays_file'])
bpy.ops.object.select_all(action='SELECT'); bpy.ops.object.delete(use_global=False)
def object_mesh(name,v,f):
 me=bpy.data.meshes.new(name); me.from_pydata(v.tolist(),[],f.tolist()); me.update(); obj=bpy.data.objects.new(name,me); bpy.context.collection.objects.link(obj)
 bm=bmesh.new(); bm.from_mesh(me); bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=1e-8); bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces)); bm.to_mesh(me); bm.free(); me.update()
 return obj
cutters=[object_mesh(c['name'],ca[c['vertices']],ca[c['faces']]) for c in cutmeta['cutters']]
outputs={}; records=[]
for m in ref['poses'][0]['meshes']:
 if m['kind']!='shell' or m['region']!='torso': continue
 v=a[m['vertices']]*s+t; f=a[m['faces']]; ob=object_mesh('torso_material_'+m['id'],v,f); initialfaces=len(ob.data.polygons); operations=[]
 for cutter in cutters:
  cv=np.array([x.co[:] for x in cutter.data.vertices]); ov=np.array([x.co[:] for x in ob.data.vertices])
  if np.any(cv.min(0)>ov.max(0)) or np.any(cv.max(0)<ov.min(0)): continue
  bpy.context.view_layer.objects.active=ob; modifier=ob.modifiers.new('Physical cavity '+cutter.name,'BOOLEAN'); modifier.operation='DIFFERENCE'; modifier.solver='EXACT'; modifier.object=cutter; bpy.ops.object.modifier_apply(modifier=modifier.name); operations.append(cutter.name)
 me=ob.data; me.calc_loop_triangles(); vv=np.array([x.co[:] for x in me.vertices],dtype=np.float64); ff=np.array([tri.vertices[:] for tri in me.loop_triangles],dtype=np.int32); key='torso_'+m['id']; outputs[key+'_v']=vv; outputs[key+'_f']=ff
 record={**m,'vertices':key+'_v','faces':key+'_f','source_triangles':len(f),'output_triangles':len(ff),'boolean_cutters':operations,'world_bounds_mm':(np.array([vv.min(0),vv.max(0)])*1000).tolist()}; records.append(record)
 path=P/(key+'_world_mm.stl')
 with path.open('wb') as file:
  file.write(b'body uniform fit + real cavity; coordinates in mm'.ljust(80,b' ')); file.write(struct.pack('<I',len(ff)))
  for tri in vv[ff]*1000:
   normal=np.cross(tri[1]-tri[0],tri[2]-tri[0]); length=np.linalg.norm(normal); normal=normal/length if length else normal; file.write(struct.pack('<12fH',*normal,*tri.ravel(),0))
 print(m['id'],'faces',len(f),'->',len(ff),'cutters',operations,flush=True)
np.savez_compressed(P/'torso_final_meshes.npz',**outputs)
(P/'torso_final_meshes.json').write_text(json.dumps(dict(arrays_file='torso_final_meshes.npz',units='metres',reference_pose=0,transform=cfg,meshes=records,method='Blender Exact solid Boolean difference. Original material groups are preserved. Void geometry is the conservative 2mm-offset relative swept robot envelope, applied to the material solids; generated inner walls and real openings retained.'),ensure_ascii=False,indent=2),encoding='utf-8')
bpy.ops.wm.save_as_mainfile(filepath=str(P/'torso_final_geometry.blend'))
