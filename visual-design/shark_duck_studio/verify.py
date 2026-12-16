import bpy, json, math, struct
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'output'
sc=bpy.context.scene
assert bpy.data.filepath.endswith('shark_duck.blend'), bpy.data.filepath
required=['01 身体 · 奶黄圆肚','02 脸颊 · 奶油黄','02 嘴喙 · 蜜桃渐变','03 鲨鱼帽 · 完整软布外壳','03 鲨鱼背鳍','04 左翅膀','04 右翅膀','05 左脚 · 三瓣软脚趾','05 右脚 · 三瓣软脚趾']
for name in required:
 ob=bpy.data.objects.get(name)
 assert ob is not None and ob.type=='MESH', name
 assert len(ob.data.vertices)>100, name
teeth=[ob for ob in sc.objects if ob.name.startswith('03 厚毛毡牙齿') and ob.type=='MESH']
assert len(teeth)==22, len(teeth)
assert len([ob for ob in sc.objects if '侧刺绣鳃' in ob.name])==6
cameras=[ob for ob in sc.objects if ob.type=='CAMERA']
assert len(cameras)==3
images=[im for im in bpy.data.images if im.name.startswith('用户参考')]
assert len(images)==1 and images[0].packed_file is not None
fur=bpy.data.collections.get('06 绒毛 · 渲染显示')
assert fur is not None and fur.hide_viewport and not fur.hide_render
vertex_count=0;hair_count=0;character_bounds=[]
for ob in sc.objects:
 if ob.type=='MESH':
  a=np.empty(len(ob.data.vertices)*3,dtype=np.float32);ob.data.vertices.foreach_get('co',a)
  assert np.isfinite(a).all(),ob.name
  vertex_count+=len(ob.data.vertices)
  if ob!=bpy.data.objects.get('摄影地面'):
   character_bounds.extend([ob.matrix_world @ __import__('mathutils').Vector(v) for v in ob.bound_box])
 if ob.type=='CURVES':
  hair_count+=len(ob.data.curves)
  a=np.empty(len(ob.data.attributes['position'].data)*3,dtype=np.float32);ob.data.attributes['position'].data.foreach_get('vector',a)
  assert np.isfinite(a).all(),ob.name
assert hair_count>600000,hair_count
bounds=np.array(character_bounds)
height=float(bounds[:,2].max()-bounds[:,2].min())
assert .27<height<.34,height
render_sizes={}
for name in ['front','three-quarter','side']:
 p=OUT/(name+'.png');data=p.read_bytes()
 assert data[:8]==b'\x89PNG\r\n\x1a\n',name
 wh=struct.unpack('>II',data[16:24]);assert wh==(1500,1500),(name,wh)
 assert len(data)>500000,name
 render_sizes[name]={'pixels':wh,'bytes':len(data)}
report={'status':'PASS','blender':bpy.app.version_string,'blend':bpy.data.filepath,'editable_meshes':len([o for o in sc.objects if o.type=='MESH']),'mesh_vertices':vertex_count,'hair_strands':hair_count,'teeth':len(teeth),'cameras':[o.name for o in cameras],'packed_reference':True,'illustrative_height_mm':round(height*1000,1),'finite_geometry':True,'renders':render_sizes}
(OUT/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
