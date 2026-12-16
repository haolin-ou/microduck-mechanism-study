import bpy,numpy as np,json,hashlib,math,datetime
from pathlib import Path
from mathutils import Vector
root=Path(__file__).resolve().parent;out=root/'output';blend=Path(bpy.data.filepath)
assert blend.name=='shark_duck_plush_v2.blend'
assert len(bpy.data.scenes)==2
assert bpy.data.images['原始参考 · 毛绒鲨鱼帽'].packed_file
hairs=[o for o in bpy.data.objects if o.type=='CURVES']
assert len(hairs)==49
assert sum(len(o.data.curves) for o in hairs)==626700
body=next(o for o in hairs if o.name.startswith('身体'))
a=np.empty(len(body.data.points)*3,dtype=np.float32);body.data.attributes['position'].data.foreach_get('vector',a)
assert np.isfinite(a).all();pts=a.reshape(-1,7,3);lengths=np.linalg.norm(np.diff(pts,axis=1),axis=2).sum(axis=1)
assert float(np.percentile(lengths,95))>.012
stand=bpy.data.scenes['01 参考图重做 · 长绒小黄鸭'];step=bpy.data.scenes['02 参考图重做 · 小步抬脚']
bpy.context.window.scene=stand;stand.frame_set(1)
foot=next(o for o in bpy.data.collections['05 左脚'].objects if o.type=='EMPTY');base=foot.evaluated_get(bpy.context.evaluated_depsgraph_get()).location.copy()
bpy.context.window.scene=step;step.frame_set(24);delta=foot.evaluated_get(bpy.context.evaluated_depsgraph_get()).location-base
assert (delta-Vector((.016,0,.021))).length<1e-5
images={}
for sc,name in [(stand,'standing.png'),(step,'small-step.png')]:
 sc.render.filepath=str(out/name)
 im=bpy.data.images.load(str(out/name),check_existing=False)
 assert tuple(im.size)==(1800,1800);assert len(im.pixels)==1800*1800*4
 images[name]={'size':list(im.size),'bytes':(out/name).stat().st_size}
 bpy.data.images.remove(im)
bpy.context.window.scene=stand;stand.frame_set(1)
bpy.ops.wm.save_as_mainfile(filepath=str(blend))
report={'verifiedAt':datetime.datetime.now(datetime.timezone.utc).isoformat(),'blend_reopened':True,'reference_packed':True,'native_curve_objects':len(hairs),'hair_strands':626700,'body_hair_length_95_percentile_mm':float(np.percentile(lengths,95))*1000,'images':images,'scenes':[s.name for s in bpy.data.scenes],'foot_lift_metres':list(delta),'sha256':hashlib.sha256(blend.read_bytes()).hexdigest(),'physical_simulation_verified':False}
(out/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print('PLUSH_VERIFIED',json.dumps(report,ensure_ascii=False))

