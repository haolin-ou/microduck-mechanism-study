"""Refine the reference-matched Blender asset, preserving the source."""
import bpy
import math
from pathlib import Path
from mathutils import Vector
ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'output'
SOURCE = ROOT.parent / 'shark_duck_rebuild_v4/output/shark_duck_rebuilt.blend'
bpy.ops.wm.open_mainfile(filepath=str(SOURCE))
stand, step = sorted(bpy.data.scenes, key=lambda scene: scene.name)
stand.name = '01 鲨鱼帽小黄鸭 · 站立'
step.name = '02 鲨鱼帽小黄鸭 · 小步抬脚'
bpy.context.window.scene = stand
stand.frame_set(1)
black = bpy.data.materials['黑玻璃纽扣眼']
bsdf = black.node_tree.nodes.get('Principled BSDF')
bsdf.inputs['Roughness'].default_value = 0.21
bsdf.inputs['Specular IOR Level'].default_value = 0.20
bsdf.inputs['Coat Weight'].default_value = 0.06
for name in ('眼睛细绒边', '鲨鱼眼细灰边'):
    mat = bpy.data.materials[name]
    bsdf = mat.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Specular IOR Level'].default_value = 0.12
    bsdf.inputs['Roughness'].default_value = 0.83
embroidery = bpy.data.materials['深灰刺绣']
embroidery.diffuse_color = (0.008, 0.007, 0.008, 1)
bsdf = embroidery.node_tree.nodes.get('Principled BSDF')
bsdf.inputs['Base Color'].default_value = embroidery.diffuse_color
bsdf.inputs['Roughness'].default_value = 1.0
bsdf.inputs['Specular IOR Level'].default_value = 0.05
bsdf.inputs['Sheen Weight'].default_value = 0.06
for ob in bpy.data.objects:
    if ob.name.startswith('右侧柔软绣鳃'):
        ob.location.y -= 0.0008
        ob.data.bevel_depth = 0.00125
    if ob.name.startswith('柔白毡牙') and ob.type == 'MESH':
        soften = ob.modifiers.new('毛毡边缘软化', 'SMOOTH')
        soften.factor = 0.15
        soften.iterations = 2
foot = bpy.data.objects['左脚 · 小步控制']
foot.animation_data_clear()
rest = foot.location.copy()
for frame, dy, dz, angle in [(1, 0, 0, 0), (24, -0.060, 0.025, -10), (48, 0, 0, 0)]:
    foot.location = rest + Vector((0, dy, dz))
    foot.rotation_euler[0] = math.radians(angle)
    foot.keyframe_insert('location', frame=frame)
    foot.keyframe_insert('rotation_euler', frame=frame)
stand.frame_set(1)
step.frame_set(24)
for sc in (stand, step):
    sc.render.resolution_x = 1800
    sc.render.resolution_y = 1800
    sc.render.resolution_percentage = 100
    sc.cycles.samples = 80
    sc.cycles.use_denoising = True
    sc.cycles.adaptive_threshold = 0.025
    sc.frame_start = 1
    sc.frame_end = 48
    sc.render.fps = 24
    sc['asset_type'] = 'Editable plush appearance model'
    sc['source_reference'] = 'User-supplied shark hood duck image, embedded'
    sc['design_scale'] = 'Approximately 270 mm tall, illustrative scale'
    sc['mechanical_validation'] = 'Not a fabrication or mechanism design'
stand.render.filepath = str(OUT / 'standing.png')
step.render.filepath = str(OUT / 'small-step.png')
fur_collection = bpy.data.collections.new('07 绒毛 · 渲染保留 / 视口可展开')
stand.collection.children.link(fur_collection)
step.collection.children.link(fur_collection)
for ob in list(bpy.data.objects):
    if ob.type == 'CURVES':
        for collection in list(ob.users_collection):
            collection.objects.unlink(ob)
        fur_collection.objects.link(ob)
fur_collection.hide_viewport = True
fur_collection.hide_render = False
notes = bpy.data.texts.get('模型说明') or bpy.data.texts.new('模型说明')
notes.clear()
notes.write('鲨鱼帽小黄鸭 — 参考图外观模型\n\n'
            '按提供图片，复用并细化 shark_duck_rebuild_v4 工程。\n'
            '身体、脸、帽子、牙齿、翅膀、脚为独立可编辑对象。\n'
            '原始参考图已打包：图像编辑器选择“原始参考图”。\n'
            '场景 01：站立；场景 02：小步抬脚。\n'
            '动画 1–48 帧；第 24 帧为抬脚姿势。\n'
            '约 103 万根原生绒毛曲线在视口隐藏，渲染保留。\n'
            '需要编辑绒毛时打开集合 07 的显示开关。\n'
            '这是外观和摆姿模型，内部机械结构与制造尺寸未设计。\n')
bpy.context.window.scene = stand
stand.frame_set(1)
bpy.ops.object.select_all(action='DESELECT')
for screen in bpy.data.screens:
    for area in screen.areas:
        if area.type == 'VIEW_3D':
            space = area.spaces.active
            space.shading.type = 'SOLID'
            space.shading.color_type = 'MATERIAL'
            space.shading.light = 'STUDIO'
            space.shading.show_shadows = True
            space.shading.show_cavity = True
            space.overlay.show_overlays = False
            space.region_3d.view_perspective = 'CAMERA'
            space.region_3d.view_camera_zoom = 0
            space.clip_start = 0.001
            space.clip_end = 100
for scene in bpy.data.scenes:
    for name, frame in [('站立', 1), ('小步抬脚', 24), ('回到站立', 48)]:
        marker = scene.timeline_markers.get(name) or scene.timeline_markers.new(name)
        marker.frame = frame
prefs = bpy.context.preferences.addons['cycles'].preferences
try:
    prefs.compute_device_type = 'OPTIX'
    prefs.get_devices()
    gpu = any(device.type == 'OPTIX' for device in prefs.devices)
    for device in prefs.devices:
        device.use = device.type == 'OPTIX' if gpu else device.type == 'CPU'
except Exception:
    gpu = False
for sc in (stand, step):
    sc.cycles.device = 'GPU' if gpu else 'CPU'
bpy.ops.wm.save_as_mainfile(filepath=str(OUT / 'shark_duck.blend'))
print('EDITABLE_MODEL_SAVED', flush=True)
for sc, frame in [(stand, 1), (step, 24)]:
    bpy.context.window.scene = sc
    sc.frame_set(frame)
    bpy.ops.render.render(write_still=True)
bpy.context.window.scene = stand
stand.frame_set(1)
print('FINAL_RENDER_COMPLETE', flush=True)
