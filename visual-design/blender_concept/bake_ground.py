import bpy,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from geometry import bounds
bpy.ops.wm.open_mainfile(filepath=str(HERE/'output/curved_robot.blend'))
scene=bpy.data.scenes['01 - Articulated Robot'];bpy.context.window.scene=scene
def bake_ground(scn,rig):
    # Presentation-only root placement; this is not a gravity/contact solver.
    samples=[]
    for frame in range(scn.frame_start,scn.frame_end+1):
        scn.frame_set(frame)
        lo,_=bounds(rig['root'])
        p=rig['root'].location.copy();p.z-=lo.z
        samples.append((frame,p))
    for frame,p in samples:
        rig['root'].location=p
        rig['root'].keyframe_insert('location',frame=frame)
    scn.frame_set(1)

bake_ground(scene,{'root':bpy.data.objects['A_ROOT']})
scene.frame_set(1)
bpy.ops.wm.save_as_mainfile(filepath=str(HERE/'output/curved_robot.blend'))
print('GROUND_PRESENTATION_BAKED',scene.frame_end)

