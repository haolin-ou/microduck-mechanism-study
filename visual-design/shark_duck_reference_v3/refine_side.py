import bpy,math,sys
from pathlib import Path
from mathutils import Vector
root=Path(__file__).resolve().parent;out=root/'output'
stand=bpy.data.scenes['01 原图对照 · 站立'];step=bpy.data.scenes['02 原图对照 · 小步抬脚']
a=next(o for o in bpy.data.collections['05 左脚'].objects if o.type=='EMPTY')
a.animation_data_clear();a.location=(.006,.048,.022);a.rotation_euler=(0,0,0)
b=next(o for o in bpy.data.collections['06 右脚'].objects if o.type=='EMPTY')
b.animation_data_clear();rest=Vector((.006,-.048,.022))
for frame,dx,dz,angle in [(1,0,0,0),(24,.016,.021,-12),(48,0,0,0)]:
 b.location=rest+Vector((dx,0,dz));b.rotation_euler[1]=math.radians(angle)
 b.keyframe_insert('location',frame=frame);b.keyframe_insert('rotation_euler',frame=frame)
cam=step.camera;cam.location=(.32,.95,.315);cam.rotation_euler=(Vector((0,0,.160))-cam.location).to_track_quat('-Z','Y').to_euler()
prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
for dev in prefs.devices:dev.use=dev.type=='OPTIX'
bpy.context.window.scene=step;step.frame_set(24)
step.render.resolution_x=1000;step.render.resolution_y=1000;step.cycles.samples=40
step.render.filepath=str(out/'side-preview.png');bpy.ops.render.render(write_still=True)
step.render.resolution_x=1800;step.render.resolution_y=1800;step.cycles.samples=128;step.render.filepath=str(out/'small-step.png')
bpy.context.window.scene=stand;stand.frame_set(1)
bpy.ops.wm.save_as_mainfile(filepath=str(out/'shark_duck_reference_v3.blend'))
