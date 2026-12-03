from pathlib import Path
import json,numpy as np
from runtime import MechanicalSimulation,DESIGN
from verify_motion import Trace,settled
s=MechanicalSimulation();nominal=s.fold_targets.copy();rows=[]
for hip,knee,neck in [(h,k,n) for h,k in [(.5,.9),(.8,1.2),(1.1,1.4),(1.4,1.5)] for n in [.35,.8,1.2]]:
 settled(s);tr=Trace(s);s.trigger_roll();tr.run(3.)
 targets=dict(zip(s.joint_names,nominal.tolist()));targets.update(left_hip_pitch=hip,left_knee=knee,left_ankle=knee-hip,right_hip_pitch=-hip,right_knee=-knee,right_ankle=hip-knee,neck_pitch=neck,head_pitch=neck)
 s.fold_targets=np.array([targets[n] for n in s.joint_names]);s.toggle_fold();tr.run(3.);s.toggle_fold();tr.run(4.)
 m=tr.metrics();row={'hip':hip,'knee':knee,'neck':neck,'rotation':m['net_forward_rotation_rad'],'up':m['final_2s_minimum_uprightness'],'final_speed':m['final_speed_m_s'],'torque':m['max_motor_torque_Nm']};rows.append(row);print(json.dumps(row),flush=True)
(DESIGN/'artifacts/recovery_trials.json').write_text(json.dumps(rows,indent=2))
