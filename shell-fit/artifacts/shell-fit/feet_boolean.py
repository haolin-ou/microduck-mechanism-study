import bpy,bmesh,sys,json,struct
from pathlib import Path
import numpy as np
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry
P=ROOT/'artifacts/shell-fit';j=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));a=np.load(P/'reference-motion/snapshots.npz');ko=np.load(P/'feet_keepout.npz');safe=np.load(P/'feet_safe_volume.npz');shells=[m for m in j['poses'][0]['meshes'] if m['kind']=='shell' and m['parent'].startswith('ankle_')];meta=dict(scale=1.4,transforms={'ankle_left':dict(scale=1.4,translation_mm=[1.36,-14.8,-4.19999]),'ankle_right':dict(scale=1.4,translation_mm=[1.36,14.8,-4.19999])},meshes=[]);arrays={};patch=np.load(P/'feet_outer_patch.npz')
def obj(name,v,f):
 me=bpy.data.meshes.new(name);me.from_pydata(v.tolist(),[],f.tolist());me.update();ob=bpy.data.objects.new(name,me);bpy.context.collection.objects.link(ob)
 bm=bmesh.new();bm.from_mesh(me);bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.00001);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me);bm.free();return ob
def geom(ob):
 ob.data.calc_loop_triangles();v=np.array([x.co[:] for x in ob.data.vertices]);f=np.array([t.vertices[:] for t in ob.data.loop_triangles]);return v,f
cutters={parent:obj('cavity_'+parent,ko[parent+'_v'],ko[parent+'_f']) for parent in meta['transforms']};safes={parent:obj('side_'+parent,safe[parent+'_v'],safe[parent+'_f']) for parent in meta['transforms']}
patches={parent:obj('patch_'+parent,patch[parent+'_v'],patch[parent+'_f']) for parent in meta['transforms']}
solepatches={parent:obj('solepatch_'+parent,patch[parent+'_sole_v'],patch[parent+'_sole_f']) for parent in meta['transforms']}
for m in shells:
 parent=m['parent'];t=np.array(meta['transforms'][parent]['translation_mm']);v=np.array(a[m['vertices']],dtype=float)*1400+t;f=np.array(a[m['faces']]);ob=obj(m['id'],v,f);beforev,beforef=geom(ob);beforeg=_Geometry(beforev,beforef,8)
 for operation,cutter in ([('UNION',patches[parent])] if m['id'] in ['35','116'] else [('UNION',solepatches[parent])] if m['id'] in ['33','114'] else [])+[('DIFFERENCE',cutters[parent]),('INTERSECT',safes[parent])]:
  bpy.context.view_layer.objects.active=ob;mod=ob.modifiers.new(operation,'BOOLEAN');mod.operation=operation;mod.solver='EXACT';mod.object=cutter;mod.use_self=True;mod.use_hole_tolerant=True;bpy.ops.object.modifier_apply(modifier=mod.name)
 v,f=geom(ob);arrays['mesh'+m['id']+'_v']=v/1000;arrays['mesh'+m['id']+'_f']=f
 bm=bmesh.new();bm.from_mesh(ob.data);boundary=sum(e.is_boundary for e in bm.edges);nonmanifold=sum(not e.is_manifold for e in bm.edges);vol=bm.calc_volume(signed=False);bm.free()
 path=P/('feet_fitted_'+m['id']+'.stl')
 with open(path,'wb') as stream:
  stream.write(b'Fitted foot shell world millimetres'.ljust(80,b'\0'));stream.write(struct.pack('<I',len(f)))
  for tri in v[f]:
   n=np.cross(tri[1]-tri[0],tri[2]-tri[0]);nn=np.linalg.norm(n);n=n/nn if nn else n;stream.write(struct.pack('<12fH',*n,*tri.reshape(-1),0))
 row=dict(m,vertices='mesh'+m['id']+'_v',faces='mesh'+m['id']+'_f',stl=str(path),stl_units='mm',vertices_count=len(v),triangles_count=len(f),boundary_edges=boundary,nonmanifold_edges=nonmanifold,volume_mm3=vol,reference_bounds_mm=[v.min(0).tolist(),v.max(0).tolist()]);meta['meshes'].append(row);print('MESH',json.dumps(row,ensure_ascii=True),flush=True)
np.savez_compressed(P/'feet_fitted_meshes.npz',**arrays);json.dump(meta,open(P/'feet_fitted.json','w',encoding='utf8'),ensure_ascii=False,indent=2)
bpy.ops.wm.save_as_mainfile(filepath=str(P/'feet_fitted.blend'))


