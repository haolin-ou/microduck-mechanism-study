import bpy,sys,json,math,struct,hashlib,bmesh
from pathlib import Path
from mathutils import Vector
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from geometry import bounds
OUT=HERE/'output'
bpy.ops.wm.open_mainfile(filepath=str(OUT/'curved_robot.blend'))
sc=bpy.data.scenes['01 - Articulated Robot'];bpy.context.window.scene=sc
root=bpy.data.objects['A_ROOT']
frames={}
lengths=[]
for frame in [1,30,45,65,80,100,115,130,150,170]:
 sc.frame_set(frame);bpy.context.view_layer.update()
 lo,hi=bounds(root)
 positions={name:list(bpy.data.objects['A_J_'+name].matrix_world.translation) for name in ['HIP_L','KNEE_L','ANKLE_L']}
 upper=(Vector(positions['HIP_L'])-Vector(positions['KNEE_L'])).length*1000
 lower=(Vector(positions['KNEE_L'])-Vector(positions['ANKLE_L'])).length*1000
 lengths.append((upper,lower))
 frames[str(frame)]={'min_z_mm':round(lo.z*1000,3),'height_mm':round((hi.z-lo.z)*1000,3),'upper_axis_mm':round(upper,4),'lower_axis_mm':round(lower,4)}
assert all(abs(x['min_z_mm']) < .02 for x in frames.values()), frames
checks={}
for o in root.children_recursive:
 if 'load-bearing cheek' not in o.name:continue
 bm=bmesh.new();bm.from_mesh(o.data)
 checks[o.name]={'boundary_edges':sum(e.is_boundary for e in bm.edges),'nonmanifold_edges':sum(not e.is_manifold for e in bm.edges)}
 bm.free()
assert all(x['nonmanifold_edges']==0 for x in checks.values()),checks
assert max(x[0] for x in lengths)-min(x[0] for x in lengths)<.001
assert max(x[1] for x in lengths)-min(x[1] for x in lengths)<.001
assert bpy.data.objects['A_J_KNEE_L'].parent==bpy.data.objects['A_J_HIP_L']
assert bpy.data.objects['A_J_ANKLE_L'].parent==bpy.data.objects['A_J_KNEE_L']
renders={}
for name in ['standing.png','comparison.png','side_structure.png']:
 blob=(OUT/name).read_bytes()
 assert blob[:8]==b'\x89PNG\r\n\x1a\n'
 width,height=struct.unpack('>II',blob[16:24])
 renders[name]={'width':width,'height':height,'bytes':len(blob)}
blob=(OUT/'robot.glb').read_bytes()
magic,version,size=struct.unpack('<4sII',blob[:12])
assert magic==b'glTF' and version==2 and size==len(blob)
report={'blend_reopened':True,'joint_hierarchy_verified':True,'rigid_axis_lengths_verified':True,
'frames':frames,'closed_curved_plates':checks,'renders':renders,
'glb_header_valid':True,'blend_sha256':hashlib.sha256((OUT/'curved_robot.blend').read_bytes()).hexdigest(),
'collision_or_dynamics_verified':False}
(OUT/'inspection.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print('VERIFIED',json.dumps(report))


