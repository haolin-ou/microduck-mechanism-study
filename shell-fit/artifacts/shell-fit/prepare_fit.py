from pathlib import Path
import json,sys,numpy as np,mujoco
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'model_editor'))
from model import load_editor_configuration
from runtime import EditorSession
from shell_inspection import export_snapshot
cfg=load_editor_configuration(root/'shark_duck_plush_v2/assembly/shark-shell-reference.json')
session=EditorSession(Path('D:/Microduck'),Path(__file__).parent/'reference-runtime')
try:
 sim=session.apply(cfg[0],colors=cfg[1],parts=cfg[2],servos=cfg[3],grasp=cfg[4])
 old=json.loads((root/'artifacts/shell-inspection/proportional-report.json').read_text(encoding='utf-8'))
 poses=[{'name':p['name'],'qpos':p['qpos']} for p in old['poses']]
 snap=export_snapshot(sim.model,cfg[2],poses,Path(__file__).parent/'reference-motion')
 pose_frames=[]
 for p in poses:
  d=mujoco.MjData(sim.model);d.qpos[:]=p['qpos'];mujoco.mj_forward(sim.model,d)
  frames={}
  for name in ('trunk_base','jaw_soft','ankle_left','ankle_right'):
   bid=sim.model.body(name).id
   frames[name]={'pos':d.xpos[bid].tolist(),'rotation':d.xmat[bid].reshape(3,3).tolist()}
  pose_frames.append(frames)
 (snap.parent/'frames.json').write_text(json.dumps(pose_frames,indent=2),encoding='utf-8')
 print(snap)
finally:session.close()
