import bpy, json, hashlib, struct, datetime
import numpy as np
from pathlib import Path
from mathutils import Vector
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'output'
blend=OUT/'shark_duck.blend'
assert Path(bpy.data.filepath).resolve()==blend.resolve()
assert len(bpy.data.scenes)==2
stand=bpy.data.scenes['01 鲨鱼帽小黄鸭 · 站立']
step=bpy.data.scenes['02 鲨鱼帽小黄鸭 · 小步抬脚']
reference=bpy.data.images['原始参考图']
assert reference.packed_file
assert hashlib.sha256(bytes(reference.packed_file.data)).hexdigest()=='5e9aeea5dd322d862961173add1a6d78cfe9cc0aa710aeef9116376d1ecccb1c'
meshes=[o for o in bpy.data.objects if o.type=='MESH']
curves=[o for o in bpy.data.objects if o.type=='CURVES']
assert len(meshes)>=35 and len(curves)>=30
strands=sum(len(o.data.curves) for o in curves)
assert strands>1000000
for ob in meshes:
    coords=np.empty(len(ob.data.vertices)*3,dtype='f')
    ob.data.vertices.foreach_get('co',coords)
    assert np.isfinite(coords).all(),ob.name
for ob in curves:
    coords=np.empty(len(ob.data.points)*3,dtype='f')
    ob.data.attributes['position'].data.foreach_get('vector',coords)
    assert np.isfinite(coords).all(),ob.name
fur=bpy.data.collections['07 绒毛 · 渲染保留 / 视口可展开']
assert fur.hide_viewport and not fur.hide_render
assert len(fur.objects)==len(curves)
for scene in (stand,step):
    assert scene.camera and scene.camera.type=='CAMERA'
    assert fur.name in scene.collection.children
foot=bpy.data.objects['左脚 · 小步控制']
bpy.context.window.scene=stand
stand.frame_set(1)
base=foot.evaluated_get(bpy.context.evaluated_depsgraph_get()).location.copy()
bpy.context.window.scene=step
step.frame_set(24)
delta=foot.evaluated_get(bpy.context.evaluated_depsgraph_get()).location-base
assert (delta-Vector((0,-.06,.025))).length<1e-5
images={}
for scene,name in ((stand,'standing.png'),(step,'small-step.png')):
    path=OUT/name
    raw=path.read_bytes()
    assert raw[:8]==b'\x89PNG\r\n\x1a\n'
    dims=struct.unpack('>II',raw[16:24])
    assert dims==(1800,1800)
    assert len(raw)>500000
    assert Path(scene.render.filepath).resolve()==path.resolve()
    im=bpy.data.images.load(str(path),check_existing=False)
    px=np.empty(len(im.pixels),dtype='f')
    im.pixels.foreach_get(px)
    assert np.isfinite(px).all() and px.std()>.1
    bpy.data.images.remove(im)
    images[name]={'pixels':list(dims),'bytes':len(raw)}
report={'verified_at':datetime.datetime.now(datetime.timezone.utc).isoformat(),'blender':bpy.app.version_string,'blend_reopened':True,'source_reference_matches_attachment':True,'mesh_objects':len(meshes),'hair_objects':len(curves),'strands':strands,'scenes':[s.name for s in bpy.data.scenes],'foot_delta_m':list(delta),'images':images,'blend_bytes':blend.stat().st_size,'sha256':hashlib.sha256(blend.read_bytes()).hexdigest()}
(OUT/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
print('DELIVERY_VERIFIED',json.dumps(report,ensure_ascii=False))
