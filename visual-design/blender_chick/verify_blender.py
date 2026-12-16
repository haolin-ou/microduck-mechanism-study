import bpy,json
from pathlib import Path
file=Path(bpy.data.filepath)
assert file.name=='chick_exterior.blend'
assert len(bpy.data.scenes)==2
assert bpy.data.scenes.get('01 小鸡 · 鲨鱼帽') is not None
assert bpy.data.scenes.get('02 小鸡 · 不戴帽') is not None
for key in ['01 小鸡身体','02 脸与五官','03 左翅膀','04 右翅膀','05 左脚','06 右脚','07 鲨鱼帽 · 可隐藏']:
 assert bpy.data.collections.get(key) is not None,key
 assert any(o.type=='MESH' for o in bpy.data.collections[key].objects),key
assert bpy.data.images['参考图 · 鲨鱼帽小鸡'].packed_file is not None
report={'blend_reopened':True,'editable_meshes':sum(o.type=='MESH' for o in bpy.data.objects),'editable_curves':sum(o.type=='CURVE' for o in bpy.data.objects),'scenes':[s.name for s in bpy.data.scenes],'packed_reference':True,'all_parts_have_named_collections':True,'default_scene':bpy.context.scene.name,'physics_or_hardware_fit_verified':False}
(file.parent/'reopen-verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print('REOPEN_VERIFIED',json.dumps(report,ensure_ascii=False))
