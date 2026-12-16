import bpy,bmesh,json,numpy as np,struct
from pathlib import Path
P=Path(__file__).resolve().parent;meta=json.load(open(P/'leg_sleeves_cutters.json',encoding='utf8'));A=np.load(P/'leg_sleeves_cutters.npz');out={};result=dict(arrays_file='leg_sleeves.npz',units='metres',reference_pose=0,meshes=[])
def obj(name,v,f):
 me=bpy.data.meshes.new(name);me.from_pydata(v.tolist(),[],f.tolist());me.update();ob=bpy.data.objects.new(name,me);bpy.context.collection.objects.link(ob);bm=bmesh.new();bm.from_mesh(me);bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.00001);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me);bm.free();return ob
for side,parent in [('left','upper_leg_left'),('right','upper_leg_right')]:
 ob=obj(side,A[parent+'_outer_v'],A[parent+'_outer_f']);cutkeys=[parent+'_inner']+[x['key'] for x in meta['parents'][parent]['cutters']]
 for key in cutkeys:
  cutter=obj(key,A[key+'_v'],A[key+'_f']);bpy.context.view_layer.objects.active=ob;mod=ob.modifiers.new('clearance','BOOLEAN');mod.operation='DIFFERENCE';mod.solver='EXACT';mod.object=cutter;bpy.ops.object.modifier_apply(modifier=mod.name);bpy.data.objects.remove(cutter,do_unlink=True)
 ob.data.calc_loop_triangles();v=np.array([x.co[:] for x in ob.data.vertices]);f=np.array([x.vertices[:] for x in ob.data.loop_triangles]);out[side+'_v']=v/1000;out[side+'_f']=f;bm=bmesh.new();bm.from_mesh(ob.data);boundary=sum(e.is_boundary for e in bm.edges);nonmanifold=sum(not e.is_manifold for e in bm.edges);volume=bm.calc_volume(signed=False);bm.free();path=P/f'leg_sleeves_{side}_world_mm.stl'
 with open(path,'wb') as stream:
  stream.write(b'Leg sleeve world mm'.ljust(80,b'\0'));stream.write(struct.pack('<I',len(f)))
  for tri in v[f]:
   n=np.cross(tri[1]-tri[0],tri[2]-tri[0]);nn=np.linalg.norm(n);n=n/nn if nn else n;stream.write(struct.pack('<12fH',*n,*tri.reshape(-1),0))
 row=dict(id='leg_sleeve_'+side,name=('左' if side=='left' else '右')+'腿口护套 · 奶黄色',parent=parent,kind='shell',region='legs',layer='surface',color='#e7bf79',vertices=side+'_v',faces=side+'_f',triangles=len(f),boundary_edges=boundary,nonmanifold_edges=nonmanifold,volume_mm3=volume,bounds_mm=[v.min(0).tolist(),v.max(0).tolist()],stl=str(path));result['meshes'].append(row);print(row,flush=True)
np.savez_compressed(P/'leg_sleeves.npz',**out);json.dump(result,open(P/'leg_sleeves.json','w',encoding='utf8'),ensure_ascii=False,indent=2);bpy.ops.wm.save_as_mainfile(filepath=str(P/'leg_sleeves.blend'))
