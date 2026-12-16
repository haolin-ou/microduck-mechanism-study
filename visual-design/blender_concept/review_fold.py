import bpy,sys
from pathlib import Path
from mathutils import Vector
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from geometry import bounds
bpy.ops.wm.open_mainfile(filepath=str(HERE/'output/curved_robot.blend'))
sc=bpy.data.scenes['02 - Pose Comparison'];bpy.context.window.scene=sc
for base,angle in [('TORSO_PITCH',30),('NECK_FOLD',10),('HEAD_PITCH',15),('LOOP',-92),('HIP_L',30),('HIP_R',30),('KNEE_L',-95),('KNEE_R',-95),('ANKLE_L',20),('ANKLE_R',20)]:
 bpy.data.objects['FOLD_A_J_'+base].rotation_euler[1]=angle*3.141592653589793/180
root=bpy.data.objects['FOLD_A_ROOT'];lo,hi=bounds(root);root.location.z-=lo.z
lo,hi=bounds(root);print('FOLD_CANDIDATE_MM',[(hi[i]-lo[i])*1000 for i in range(3)])
sc.render.resolution_x=1800;sc.render.resolution_y=1000;sc.render.filepath=str(HERE/'output/fold_review.png')
bpy.ops.render.render(write_still=True)


