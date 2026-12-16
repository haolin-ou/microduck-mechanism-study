import bpy,json,numpy as np
from pathlib import Path
bpy.context.window.scene=bpy.data.scenes[0];bpy.context.scene.frame_set(1)
dg=bpy.context.evaluated_depsgraph_get();rows=[]
for o in bpy.context.scene.objects:
 if o.type not in ('MESH','CURVE','CURVES'):continue
 if any(c.name.startswith('09') for c in o.users_collection):continue
 row=dict(name=o.name,type=o.type,groups=[c.name for c in o.users_collection],materials=[m.name for m in o.data.materials])
 if o.type!='CURVES':
  ev=o.evaluated_get(dg);me=ev.to_mesh();v=np.array([ev.matrix_world@v.co for v in me.vertices]);row.update(vertices=len(v),low=v.min(0).tolist(),high=v.max(0).tolist());ev.to_mesh_clear()
 else:row.update(strands=len(o.data.curves),points=len(o.data.points))
 rows.append(row)
p=Path(__file__).parent/'blend-inspection.json';p.write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')
print('EXAMINED',len(rows),'objects')
