import bpy,json
from pathlib import Path
scene=bpy.context.scene
assert len(bpy.data.scenes)==1
clothes=[o for o in scene.objects if 'simulation_mount' in o]
assert len(clothes)==116
for o in clothes:assert o.parent.name=='机构 / '+o['simulation_mount'],o.name
hair=[o for o in clothes if o.type=='CURVES']
assert len(hair)==49 and sum(len(o.data.curves) for o in hair)==626700
mechanism=bpy.data.collections['00 原型机 · 原始机械结构']
assert sum(o.type=='MESH' for o in mechanism.objects)==70
p=Path(bpy.data.filepath).parent/'blend-verification.json'
p.write_text(json.dumps(dict(reopened=True,mounted_objects=len(clothes),mechanism_meshes=70,hair_strands=626700),indent=2),encoding='utf-8')
print('ASSEMBLED_BLEND_VERIFIED')
