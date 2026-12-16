import bpy,json,numpy as np
from pathlib import Path
from mathutils import Matrix,Vector
from mathutils.bvhtree import BVHTree
P=Path(__file__).parent;root=P.parents[1];assembly=root/'shark_duck_plush_v2/assembly'
bpy.ops.wm.open_mainfile(filepath=str(assembly/'microduck_with_shark_shell.blend'))
scene=bpy.context.scene
transforms={'trunk_base':json.loads((P/'torso_final_transform.json').read_text()),'jaw_soft':json.loads((P/'head_final_transform.json').read_text())}
transforms.update(json.loads((P/'feet_fitted.json').read_text(encoding='utf-8'))['transforms'])
support={};datasets=[]
for name in ['head_final_meshes','torso_final_meshes','feet_fitted','neck_sleeve_compact','leg_sleeves']:
 path=P/(name+'.json')
 if not path.exists():continue
 d=json.loads(path.read_text(encoding='utf-8'));a=np.load(P/(d.get('arrays_file') or 'feet_fitted_meshes.npz'))
 for m in d['meshes']:
  v=a[m['vertices']];f=a[m['faces']];datasets.append((m,v,f))
  support.setdefault(m['parent'],[]).append(BVHTree.FromPolygons(v.tolist(),f.tolist(),all_triangles=True))
source_objects=[o for o in list(scene.objects) if o.get('simulation_mount')]
groom=[]
for ob in source_objects:
 parent=ob['simulation_mount'];tr=transforms[parent]
 if ob.type!='CURVES':
  ob.hide_render=True;ob.hide_set(True);ob.hide_viewport=True
  continue
 aff=np.eye(4);aff[:3,:3]*=tr['scale'];aff[:3,3]=np.array(tr['translation_mm'])/1000;ob.matrix_world=Matrix(aff)@ob.matrix_world
 data=ob.data;raw=np.empty(len(data.points)*3);data.attributes['position'].data.foreach_get('vector',raw)
 count=len(data.curves);assert len(raw)==count*7*3
 roots=raw.reshape(count,7,3)[:,0,:];wm=np.array(ob.matrix_world);roots=roots@wm[:3,:3].T+wm[:3,3]
 remove=np.array([min(t.find_nearest(p)[3] for t in support[parent])>.001 for p in roots],dtype=bool)
 attr=data.attributes.get('shell_fit_unsupported') or data.attributes.new('shell_fit_unsupported','BOOLEAN','CURVE');attr.data.foreach_set('value',remove)
 group=bpy.data.node_groups.new('Remove unsupported fur roots - '+ob.name,'GeometryNodeTree');group.interface.new_socket(name='Geometry',in_out='INPUT',socket_type='NodeSocketGeometry');group.interface.new_socket(name='Geometry',in_out='OUTPUT',socket_type='NodeSocketGeometry')
 inp=group.nodes.new('NodeGroupInput');out=group.nodes.new('NodeGroupOutput');delete=group.nodes.new('GeometryNodeDeleteGeometry');delete.domain='CURVE';named=group.nodes.new('GeometryNodeInputNamedAttribute');named.data_type='BOOLEAN';named.inputs['Name'].default_value='shell_fit_unsupported'
 group.links.new(inp.outputs['Geometry'],delete.inputs['Geometry']);group.links.new(named.outputs['Attribute'],delete.inputs['Selection']);group.links.new(delete.outputs['Geometry'],out.inputs['Geometry']);mod=ob.modifiers.new('Only fur supported by final shell','NODES');mod.node_group=group
 groom.append(dict(name=ob.name,total=count,retained=int(count-remove.sum())));print('groom',ob.name,count,int(remove.sum()),flush=True)
collection=bpy.data.collections.new('08 分区包覆 · 实际空心壳体与活动护套');scene.collection.children.link(collection)
for m,v,f in datasets:
 me=bpy.data.meshes.new(m['name']);me.from_pydata(v.tolist(),[],f.tolist());me.update();ob=bpy.data.objects.new(m['name'],me);collection.objects.link(ob)
 material_name=m['name'].split(' · ',1)[-1];mat=bpy.data.materials.get(material_name)
 if mat is None:
  mat=bpy.data.materials.new(m['name']+'材质');color=m.get('color','#D3AF65');rgb=np.array([int(color[i:i+2],16)/255 for i in [1,3,5]]);rgb=np.where(rgb<=.04045,rgb/12.92,((rgb+.055)/1.055)**2.4);mat.diffuse_color=(*rgb,1);mat.use_nodes=True;mat.node_tree.nodes.get('Principled BSDF').inputs['Base Color'].default_value=(*rgb,1);mat.node_tree.nodes.get('Principled BSDF').inputs['Roughness'].default_value=.85
 me.materials.append(mat);ob.parent=bpy.data.objects.get('机构 / '+m['parent']);ob.matrix_world=Matrix.Identity(4);ob['simulation_mount']=m['parent'];ob['real_hollow_material']=True
 for poly in me.polygons:poly.use_smooth=True
scene.name='分区放大包覆 · 27.16cm原型机'
scene['说明']='原型机尺寸、质量和关节不变。头112%、身体105%、脚140%以原始外壳装配版为基准，并增加真实空心颈套和腿套。外壳之间及步态与地面仍需优化；详见包覆检查报告。外壳质量未标定。'
scene.camera.location=(.77,-.64,.4);target=Vector((0,0,.20));scene.camera.rotation_euler=(target-scene.camera.location).to_track_quat('-Z','Y').to_euler()
for screen in bpy.data.screens:
 for area in screen.areas:
  if area.type=='VIEW_3D':
   sp=area.spaces.active;sp.shading.type='MATERIAL';sp.region_3d.view_distance=.9;sp.region_3d.view_location=target;sp.region_3d.view_rotation=(target-Vector((.65,-.55,.34))).to_track_quat('-Z','Y')
scene.render.filepath=str(assembly/'wrapped-render.png')
bpy.ops.wm.save_as_mainfile(filepath=str(assembly/'microduck_shell_wrapped.blend'))
(P/'native-verification.json').write_text(json.dumps(dict(groom=groom,shell_material_meshes=len(datasets),robot_objects=len([o for o in scene.objects if o.name.startswith('原型机 / ')]),file=str(assembly/'microduck_shell_wrapped.blend')),ensure_ascii=False,indent=2),encoding='utf-8')
