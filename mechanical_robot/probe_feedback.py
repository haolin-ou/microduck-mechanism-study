from pathlib import Path
import json,math,numpy as np
from runtime import MechanicalSimulation,DESIGN
s=MechanicalSimulation(); setter=s.policy.set_position_targets;mode={'kp':0,'kd':0};idx={n:i for i,n in enumerate(s.joint_names)}
def controlled(targets):
 a=np.asarray(targets).copy()
 if s.mode in ('folding','folded','unfolding'):
  R=s.data.xmat[s.trunk_id].reshape(3,3);pitch=math.atan2(R[0,2],R[2,2]);rate=float(s.data.qvel[s.root_dof_adr+4]);delta=np.clip(mode['kp']*pitch+mode['kd']*rate,-.3,.3)
  a[idx['left_ankle']]+=delta;a[idx['right_ankle']]-=delta
  a=np.clip(a,s.joint_limits[:,0],s.joint_limits[:,1])
 setter(a)
s.policy.set_position_targets=controlled
rows=[]
for kp,kd in [(0,0),(.4,.05),(.8,.08),(1.5,.1),(2.5,.16),(-.5,-.05)]:
 mode.update(kp=kp,kd=kd);s.reset()
 for _ in range(100):s.step()
 s.toggle_fold();up=[]
 for _ in range(250):s.step();up.append(s.uprightness())
 fold=dict(min_up=min(up),final_up=up[-1],xyz=s.data.qpos[:3].tolist(),rmse=float(np.sqrt(np.mean((s.data.qpos[s.policy.joint_qpos_indices]-s.fold_targets)**2))))
 s.toggle_fold();up=[]
 for _ in range(250):s.step();up.append(s.uprightness())
 row=dict(kp=kp,kd=kd,fold=fold,unfold_up=up[-1],unfold_last2_min_up=min(up[-100:]),finite=bool(np.isfinite(s.data.qpos).all()))
 rows.append(row);print(json.dumps(row),flush=True)
(DESIGN/'artifacts/fold_feedback_probe.json').write_text(json.dumps(rows,indent=2))
