import bpy,math
from pathlib import Path
from mathutils import Vector
root=Path(__file__).resolve().parent;out=root/'output'
stand=bpy.data.scenes['01 原图对照 · 站立'];step=bpy.data.scenes['02 原图对照 · 小步抬脚']
bpy.context.window.scene=stand;stand.frame_set(1)
for ob in bpy.data.objects:
 if '眼 · 细棕边' in ob.name or '眼 · 黑亮圆眼' in ob.name:
  black='黑亮' in ob.name
  for v in ob.data.vertices:v.co.x*=.55 if black else .4
  ob.location.x-=.0035 if black else .0005
  n=Vector(((ob.location.x-.015)/(.049**2),ob.location.y/(.075**2),(ob.location.z-.228)/(.059**2))).normalized()
  ob.rotation_euler=n.to_track_quat('X','Z').to_euler()
 if '鲨鱼帽 · ' in ob.name and '细眼圈' in ob.name:
  ob.data.materials.clear();ob.data.materials.append(bpy.data.materials['鲨鱼帽 · 灰绒布'])
b=next(o for o in bpy.data.collections['06 右脚'].objects if o.type=='EMPTY');b.animation_data_clear();rest=Vector((.006,-.048,.022))
for frame,dx,dz,angle in [(1,0,0,0),(24,.032,.021,-12),(48,0,0,0)]:
 b.location=rest+Vector((dx,0,dz));b.rotation_euler[1]=math.radians(angle);b.keyframe_insert('location',frame=frame);b.keyframe_insert('rotation_euler',frame=frame)
cam=step.camera;cam.location=(.44,.94,.315);cam.rotation_euler=(Vector((0,0,.160))-cam.location).to_track_quat('-Z','Y').to_euler()
prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
for dev in prefs.devices:dev.use=dev.type=='OPTIX'
for scene,name in [(stand,'standing.png'),(step,'small-step.png')]:
 scene.cycles.samples=96;scene.render.resolution_x=1800;scene.render.resolution_y=1800;scene.render.filepath=str(out/name)
bpy.context.window.scene=stand;stand.frame_set(1);bpy.ops.wm.save_as_mainfile(filepath=str(out/'shark_duck_reference_v3.blend'))
bpy.ops.render.render(write_still=True)
bpy.context.window.scene=step;step.frame_set(24);bpy.ops.render.render(write_still=True)
bpy.context.window.scene=stand;stand.frame_set(1)
