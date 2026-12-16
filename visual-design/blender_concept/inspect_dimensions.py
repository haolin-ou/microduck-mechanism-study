import bpy, json
from mathutils import Vector
bpy.ops.wm.open_mainfile(filepath=str(__import__('pathlib').Path(__file__).resolve().parent / 'output' / 'curved_robot.blend'))
bpy.context.window.scene=bpy.data.scenes['01 - Articulated Robot']
bpy.context.scene.frame_set(1);bpy.context.view_layer.update()
root=bpy.data.objects['A_ROOT']
print('ROOT', list(root.scale),list(root.location))
deps=bpy.context.evaluated_depsgraph_get()
rows=[]
for o in root.children_recursive:
 if o.type not in {'MESH','CURVE'}:continue
 ev=o.evaluated_get(deps)
 vs=[ev.matrix_world@Vector(v) for v in ev.bound_box]
 dims=[max(v[i] for v in vs)-min(v[i] for v in vs) for i in range(3)]
 rows.append((max(dims),o.name,dims,list(o.scale),list(o.location),[list(v) for v in ev.bound_box][:2]))
print(json.dumps(sorted(rows,reverse=True)[:12]))


