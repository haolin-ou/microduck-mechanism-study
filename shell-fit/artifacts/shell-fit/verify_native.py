import bpy,hashlib,json,numpy as np
from pathlib import Path
P=Path(__file__).parent;root=P.parents[1];folder=root/'shark_duck_plush_v2/assembly'
def robots():
 out={}
 for ob in bpy.context.scene.objects:
  if not ob.name.startswith('原型机 / '):continue
  me=ob.data;v=np.array([x.co[:] for x in me.vertices],dtype=np.float64);world=np.array(ob.matrix_world);out[ob.name]=hashlib.sha256(v.tobytes()+world.tobytes()).hexdigest()
 return out
bpy.ops.wm.open_mainfile(filepath=str(folder/'microduck_with_shark_shell.blend'));before=robots()
bpy.ops.wm.open_mainfile(filepath=str(folder/'microduck_shell_wrapped.blend'));after=robots();assert before==after and len(before)==70
collection=bpy.data.collections['08 分区包覆 · 实际空心壳体与活动护套'];assert len(collection.objects)==22
assert all(len(ob.data.vertices)>0 and ob.get('real_hollow_material') for ob in collection.objects)
dg=bpy.context.evaluated_depsgraph_get();grooms=[]
for ob in bpy.context.scene.objects:
 if ob.type!='CURVES' or not ob.get('simulation_mount'):continue
 ev=ob.evaluated_get(dg);actual=len(ev.data.curves);expected=len(ob.data.curves)-sum(x.value for x in ob.data.attributes['shell_fit_unsupported'].data);assert actual==expected,(ob.name,actual,expected);grooms.append(actual)
source=root/'shark_duck_plush_v2/output/shark_duck_plush_v2.blend';sha=hashlib.sha256(source.read_bytes()).hexdigest();assert sha=='f2d225eaf53b48f355cfc178e99c473616d4c8c5b17966659dd55b5a92d63b90'
report=dict(robot_objects_unchanged=70,shell_solid_meshes=22,retained_native_hair_curves=sum(grooms),groom_modifiers_verified=len(grooms),original_source_sha256=sha)
(P/'native-final-verification.json').write_text(json.dumps(report,indent=2),encoding='utf-8');print('NATIVE_VERIFIED',report,flush=True)
