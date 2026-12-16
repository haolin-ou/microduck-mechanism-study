import bpy,json,math,hashlib,datetime
from pathlib import Path
from mathutils import Vector
root=Path(__file__).resolve().parent
out=root/'output'
file=Path(bpy.data.filepath)
assert file.name=='shark_duck.blend'
assert len(bpy.data.scenes)==2
stand=bpy.data.scenes['01 站立 · 鲨鱼帽小黄鸭']
step=bpy.data.scenes['02 小步抬脚 · 侧面']
assert bpy.data.images['当前参考图 · 鲨鱼帽小黄鸭'].packed_file
assert sum(o.name.startswith('鲨鱼帽 · 软布牙') for o in bpy.data.objects)==20
assert all(bpy.data.objects.get(x) for x in ['鲨鱼帽 · 顶背鳍','鲨鱼帽 · 左侧鳍','鲨鱼帽 · 右侧鳍'])
assert sum(len(o.particle_systems) for o in bpy.data.objects)==28
bpy.context.window.scene=stand;stand.frame_set(1)
pivot=bpy.data.objects['05 左脚 / 整组控制']
p1=pivot.location.copy()
stand.frame_set(24);delta=pivot.location-p1
assert (delta-Vector((.021,0,.027))).length<1e-5,tuple(delta)
assert abs(pivot.rotation_euler.y-math.radians(-15))<1e-5
bpy.context.window.scene=step;step.frame_set(24)
assert step.camera.name=='相机 · 抬脚侧面'
assert abs(pivot.location.z-p1.z-.027)<1e-5
bpy.context.window.scene=stand;stand.frame_set(1)
assert stand.camera.name=='相机 · 站立正面'
images={}
for name in ['standing.png','small-step.png']:
 p=out/name;im=bpy.data.images.load(str(p),check_existing=False)
 assert tuple(im.size)==(1600,1600),tuple(im.size)
 # Read pixel data, so this check goes beyond file existence or PNG headers.
 assert len(im.pixels)==1600*1600*4
 center=tuple(im.pixels[(800*1600+800)*4:(800*1600+800)*4+4])
 corner=tuple(im.pixels[(40*1600+40)*4:(40*1600+40)*4+4])
 assert all(math.isfinite(v) for v in center+corner)
 assert min(corner[:3])>.85,corner
 images[name]={'width':1600,'height':1600,'bytes':p.stat().st_size,'center_pixel':center,'corner_pixel':corner}
 bpy.data.images.remove(im)
report={'verifiedAt':datetime.datetime.now(datetime.timezone.utc).isoformat(),'blend_reopened':True,'blender_version':bpy.app.version_string,'scenes':[s.name for s in bpy.data.scenes],'mesh_objects':sum(o.type=='MESH' for o in bpy.data.objects),'hair_systems':28,'felt_teeth':20,'shark_fins':3,'reference_packed':True,'foot_lift_metres':list(delta),'images':images,'mechanical_or_physics_validation':False,'blend_sha256':hashlib.sha256(file.read_bytes()).hexdigest()}
(out/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print('VERIFIED',json.dumps(report,ensure_ascii=False))
