"""Fit the supplied plush asset to the actual prototype, without editing the source blend."""
import bpy, numpy as np, json, struct, hashlib, math
from pathlib import Path
from collections import defaultdict
from mathutils import Matrix, Vector
ROOT=Path(__file__).resolve().parent
WORK=ROOT.parent/'artifacts'/'plush-shell'
OUT=ROOT/'assembly';OUT.mkdir(exist_ok=True)
MESHES=OUT/'meshes';MESHES.mkdir(exist_ok=True)
frames=json.loads((WORK/'prototype-frames.json').read_text())
source=Path(bpy.data.filepath)
scene=bpy.data.scenes['01 参考图重做 · 长绒小黄鸭'];bpy.context.window.scene=scene;scene.frame_set(1)
dg=bpy.context.evaluated_depsgraph_get()
mounts={'01':'trunk_base','02':'jaw_soft','03':'trunk_base','04':'trunk_base','05':'ankle_left','06':'ankle_right','07':'jaw_soft'}
labels={'trunk_base':'身体外壳','jaw_soft':'头脸与鲨鱼帽','ankle_left':'左脚套','ankle_right':'右脚套'}
def fit(group):
 if group in ('02','07'):scale=np.array([1.10,1.00,1.02]);shift=np.array([.033,0,.035])
 elif group in ('05','06'):
  sign=1 if group=='05' else -1
  scale=np.array([1.3,1.35,1.6]);shift=np.array([-.008,sign*(.042-.048*1.35),-.0002])
 else:
  scale=np.array([.95,.90,1.12]);shift=np.array([-.012,0,.121])-np.array([-.007,0,.097])*scale
 return scale,shift

def color(mat):
 if mat is None:return [.7,.7,.7,1]
 if mat.use_nodes:
  ramp=next((n for n in mat.node_tree.nodes if n.type=='VALTORGB'),None)
  if ramp:return list(ramp.color_ramp.elements[-1].color)
 return list(mat.diffuse_color)

def save_stl(path,tri):
 dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
 n=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]);length=np.linalg.norm(n,axis=1)
 valid=length>1e-15;tri=tri[valid];n=n[valid]/length[valid,None]
 a=np.zeros(len(tri),dtype=dtype);a['normal']=n;a['vertices']=tri
 path.write_bytes(b'Plush shell from supplied Blender source; visual only'.ljust(80,b' ')+struct.pack('<I',len(a))+a.tobytes())
 return len(a)

chunks=defaultdict(list);materials={};objects=[];fur_count=0
for obj in list(scene.objects):
 groups=[c.name[:2] for c in obj.users_collection if c.name[:2] in mounts]
 if not groups or obj.type not in ('MESH','CURVE','CURVES'):continue
 group=groups[0];parent=mounts[group];scale,shift=fit(group)
 world=np.array(obj.matrix_world);objects.append((obj,group,world.copy()))
 if obj.type=='CURVES':
  count=len(obj.data.curves);number=max(16,round(count*12000/626700))
  ids=np.linspace(0,count-1,min(number,count),dtype=int)
  raw=np.empty(len(obj.data.points)*3);obj.data.attributes['position'].data.foreach_get('vector',raw)
  # Source groom has exactly seven points per strand; sample three along it.
  assert len(raw)==count*7*3
  points=raw.reshape(count,7,3)[ids][:,[0,3,6],:]
  points=points@world[:3,:3].T+world[:3,3]
  tangent=points[:,2]-points[:,0];tangent/=np.maximum(np.linalg.norm(tangent,axis=1,keepdims=True),1e-12)
  cross=np.cross(tangent,np.array([0.,0.,1.]));bad=np.linalg.norm(cross,axis=1)<.05;cross[bad]=np.cross(tangent[bad],[0.,1.,0.])
  cross/=np.linalg.norm(cross,axis=1,keepdims=True);other=np.cross(tangent,cross)
  radius=.00017 if group in ('01','03','04') else .000095
  rings=[]
  for t,factor in enumerate([1.,.65,.08]):
   rings.append(np.stack([points[:,t]+radius*factor*(cross*math.cos(k*math.tau/3)+other*math.sin(k*math.tau/3)) for k in range(3)],axis=1))
  verts=np.stack(rings,axis=1).reshape(len(ids),9,3)
  fs=[]
  for r in range(2):
   for k in range(3):
    a=r*3+k;b=r*3+(k+1)%3;fs.extend([[a,b,b+3],[a,b+3,a+3]])
  fs.extend([[2,1,0],[6,7,8]])
  tri=verts[:,np.array(fs)].reshape(-1,3,3);mat=obj.data.materials[0];fur_count+=len(ids)
  key=(parent,mat.name);chunks[key].append(tri*scale+shift);materials[key]=mat
 else:
  ev=obj.evaluated_get(dg);mesh=ev.to_mesh();mesh.calc_loop_triangles()
  verts=np.empty(len(mesh.vertices)*3);mesh.vertices.foreach_get('co',verts)
  verts=verts.reshape(-1,3)@np.array(ev.matrix_world)[:3,:3].T+np.array(ev.matrix_world)[:3,3]
  vertices=verts*scale+shift
  bymat=defaultdict(list)
  for t in mesh.loop_triangles:bymat[t.material_index].append(tuple(t.vertices))
  for index,faces in bymat.items():
   mat=obj.data.materials[index] if len(obj.data.materials)>index else None
   key=(parent,mat.name if mat else 'default');chunks[key].append(vertices[np.array(faces)]);materials[key]=mat
  ev.to_mesh_clear()

parts=[];manifest=[]
for index,(key,arrays) in enumerate(chunks.items()):
 parent,material_name=key;tri=np.concatenate(arrays)
 rotation=np.array(frames[parent]['rotation']);origin=np.array(frames[parent]['pos'])
 local=(tri-origin)@rotation
 low=local.min((0,1));high=local.max((0,1));size=high-low;center=(low+high)/2
 filename=f'shell_{index:02d}.stl';count=save_stl(MESHES/filename,local)
 rgba=color(materials[key]);rgb=np.clip(np.array(rgba[:3]),0,1)
 # Convert the source linear colors to the editor color picker encoding.
 rgb=np.where(rgb<=.0031308,rgb*12.92,1.055*rgb**(1/2.4)-.055)
 hexcolor='#'+''.join(f'{int(round(c*255)):02X}' for c in rgb)
 identifier=hashlib.sha256(('plush-v2-'+parent+'-'+material_name).encode()).hexdigest()[:32]
 part=dict(id=identifier,name=labels[parent]+' · '+material_name,kind='mesh',parent=parent,pos_mm=(center*1000).tolist(),rot_deg=[0.,0.,0.],size_mm=(size*1000).tolist(),mass_g=0.,thickness_mm=2.,color=hexcolor,collision=False,mesh_file=str((MESHES/filename).resolve()))
 if parent=='jaw_soft' and material_name.startswith('嘴 ·'):
  scale,shift=fit('02');beak=np.array([.0987,0.,.193])*scale+shift
  part['mouth_tip_fraction']=np.clip(((beak-origin)@rotation-center)/size,-.5,.5).tolist()
 parts.append(part);manifest.append(dict(file=filename,parent=parent,material=material_name,triangles=count,bounds_world_mm=[(tri.min((0,1))*1000).tolist(),(tri.max((0,1))*1000).tolist()]))
assert len(parts)<=32
(OUT/'parts.json').write_text(json.dumps(parts,ensure_ascii=False,indent=2),encoding='utf-8')
report=dict(source=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),parts=len(parts),preview_hair_strands=fur_count,source_hair_strands=626700,total_triangles=sum(m['triangles'] for m in manifest),mass_g=0.,collision=False,meshes=manifest)
(OUT/'manifest.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')

# Native Blender delivery keeps the full source groom and adds the real mechanism.
meta=json.loads((WORK/'prototype-meshes.json').read_text());npz=np.load(WORK/'prototype-meshes.npz')
mechanism=bpy.data.collections.new('00 原型机 · 原始机械结构');scene.collection.children.link(mechanism)
mount_objects={}
for i,b in enumerate(meta['bodies']):
 if i==0:continue
 ob=bpy.data.objects.new('机构 / '+b['name'],None);mechanism.objects.link(ob);ob.empty_display_size=.008
 matrix=np.eye(4);matrix[:3,:3]=b['rotation'];matrix[:3,3]=b['pos'];ob.matrix_world=Matrix(matrix)
 mount_objects[b['name']]=ob
for i,b in enumerate(meta['bodies']):
 if i==0 or b['parent']==0:continue
 ob=mount_objects[b['name']];world=ob.matrix_world.copy();ob.parent=mount_objects[meta['bodies'][b['parent']]['name']];ob.matrix_world=world
for m in meta['meshes']:
 mesh=bpy.data.meshes.new('原型机 / '+m['name']);mesh.from_pydata(npz[m['key']+'v'].tolist(),[],npz[m['key']+'f'].tolist());mesh.update()
 ob=bpy.data.objects.new(mesh.name,mesh);mechanism.objects.link(ob)
 mat=bpy.data.materials.new('机构材质 / '+m['key']);mat.diffuse_color=m['color'];mat.use_nodes=True;next(n for n in mat.node_tree.nodes if n.type=='BSDF_PRINCIPLED').inputs['Base Color'].default_value=m['color'];next(n for n in mat.node_tree.nodes if n.type=='BSDF_PRINCIPLED').inputs['Metallic'].default_value=.35
 ob.data.materials.append(mat);world=ob.matrix_world.copy();ob.parent=mount_objects[meta['bodies'][m['body']]['name']];ob.matrix_world=world
 for poly in mesh.polygons:poly.use_smooth=True
for ob,group,world in objects:
 scale,shift=fit(group);affine=np.eye(4);affine[:3,:3]=np.diag(scale);affine[:3,3]=shift
 ob.parent=mount_objects[mounts[group]];ob.matrix_world=Matrix(affine@world)
 ob['simulation_mount']=mounts[group]
scene.name='外壳装配 · 原型机与鲨鱼鸭'
for other in list(bpy.data.scenes):
 if other!=scene:bpy.data.scenes.remove(other)
scene.camera.location=(.72,-.65,.39);scene.camera.rotation_euler=(Vector((0,0,.18))-scene.camera.location).to_track_quat('-Z','Y').to_euler()
scene['说明']='外壳已对齐原型机并按头、躯干、左右脚绑定。实际运动请打开同目录 JSON 方案。未标定外壳质量、布料或接触。'
scene.render.filepath=str(OUT/'assembled-render.png')
# Save a useful material-colored viewport looking toward the face.
for screen in bpy.data.screens:
 for area in screen.areas:
  if area.type=='VIEW_3D':
   sp=area.spaces.active;sp.shading.type='MATERIAL';sp.region_3d.view_distance=.8;sp.region_3d.view_location=(0,0,.18)
   sp.region_3d.view_rotation=(Vector((0,0,.18))-Vector((.65,-.55,.32))).to_track_quat('-Z','Y')
bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'microduck_with_shark_shell.blend'))
print('SHELL_EXPORT',json.dumps({k:v for k,v in report.items() if k!='meshes'},ensure_ascii=False))
