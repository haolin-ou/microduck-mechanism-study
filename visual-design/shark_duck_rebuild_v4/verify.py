import bpy,numpy as np,json,hashlib,datetime
from pathlib import Path
from mathutils import Vector
root=Path(__file__).resolve().parent;out=root/'output';blend=Path(bpy.data.filepath)
assert blend.name=='shark_duck_rebuilt.blend'
assert bpy.data.images['原始参考图'].packed_file
stand=bpy.data.scenes['01 原图轮廓重建 · 站立'];step=bpy.data.scenes['02 原图轮廓重建 · 小步抬脚']
curves=[o for o in bpy.data.objects if o.type=='CURVES'];assert len(curves)>20
strands=sum(len(o.data.curves) for o in curves);assert strands>600000
body=next(o for o in curves if o.name.startswith('矮胖身体'))
a=np.empty(len(body.data.points)*3,dtype='f');body.data.attributes['position'].data.foreach_get('vector',a);assert np.isfinite(a).all()
pivot=bpy.data.objects['左脚 · 小步控制']
bpy.context.window.scene=stand;stand.frame_set(1);base=pivot.evaluated_get(bpy.context.evaluated_depsgraph_get()).location.copy()
bpy.context.window.scene=step;step.frame_set(24);delta=pivot.evaluated_get(bpy.context.evaluated_depsgraph_get()).location-base
assert (delta-Vector((0,-.052,.020))).length<1e-5
images={}
for scene,name in [(stand,'standing.png'),(step,'small-step.png')]:
 im=bpy.data.images.load(str(out/name),check_existing=False);assert tuple(im.size)==(1800,1800);images[name]={'pixels':list(im.size),'bytes':(out/name).stat().st_size};bpy.data.images.remove(im)
 assert scene.render.filepath==str(out/name)
bpy.context.window.scene=stand;stand.frame_set(1)
notes=bpy.data.texts.get('模型说明') or bpy.data.texts.new('模型说明');notes.clear();notes.write('根据用户原始图片重新建立轮廓和软填充曲面。\n参考图已内嵌；原生毛发曲线可在对应集合中隐藏。\n场景菜单可切换站立和小步抬脚；小步由左脚控制器关键帧驱动。\n本文件为外观模型。')
bpy.ops.wm.save_as_mainfile(filepath=str(blend))
report={'verifiedAt':datetime.datetime.now(datetime.timezone.utc).isoformat(),'blender':bpy.app.version_string,'blend_reopened':True,'reference_packed':True,'scenes':[s.name for s in bpy.data.scenes],'hair_objects':len(curves),'strands':strands,'foot_delta':list(delta),'images':images,'sha256':hashlib.sha256(blend.read_bytes()).hexdigest()}
(out/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8');print('REBUILD_VERIFIED',json.dumps(report,ensure_ascii=False))
