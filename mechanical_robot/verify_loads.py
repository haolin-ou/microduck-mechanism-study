"""Steady support motor loads; no interpretation as certified physical capacity."""
from pathlib import Path
import json,hashlib
import numpy as np
from runtime import MechanicalSimulation,DESIGN
s=MechanicalSimulation();rows={}
for name in ['stand','fold']:
 s.reset()
 for _ in range(150):s.step()
 if name=='fold':
  s.toggle_fold()
  for _ in range(200):s.step()
 torque=[];up=[]
 for _ in range(150):s.step();torque.append(s.data.actuator_force.copy());up.append(s.uprightness())
 force=np.array(torque)
 rows[name]={'minimum_uprightness':min(up),'rms_Nm':dict(zip(s.joint_names,np.sqrt((force**2).mean(0)).tolist())),'maximum_absolute_Nm':dict(zip(s.joint_names,np.abs(force).max(0).tolist()))}
result={'robot_xml_sha256':hashlib.sha256((DESIGN/'robot.xml').read_bytes()).hexdigest(),'scenarios':rows,'note':'Steady support force from BAM/MuJoCo contacts, sampled last3s after settling. Original BAM voltage7.4V and cap are simulation assumptions. No real continuous-torque, thermal or shaft-strength certification.'}
(DESIGN/'artifacts/steady_motor_loads.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
