from pathlib import Path
import json,hashlib
import mujoco
from runtime import MechanicalSimulation,DESIGN
from clearance import check
model_hash=hashlib.sha256((DESIGN/'robot.xml').read_bytes()).hexdigest();s=MechanicalSimulation();rows=[]
for label in ['standing','walking','fold','unfold','roll']:
 s.reset()
 for _ in range(100):s.step()
 if label=='fold':s.toggle_fold()
 if label=='unfold':
  s.toggle_fold()
  for _ in range(250):s.step()
  s.toggle_fold()
 if label=='roll':s.trigger_roll()
 for i in range(11):
  if i:
   for _ in range(20):s.step((.4,0,0) if label=='walking' else (0,0,0))
  r=check(s.model,s.data);r.update(scenario=label,sample=i,time=float(s.data.time),qpos=s.data.qpos.tolist(),uprightness=s.uprightness());rows.append(r)
  print(label,i,r['passed'],len(r['intersections']),flush=True)
report={'robot_xml_sha256':model_hash,'samples':rows,'passed':all(r['passed'] for r in rows),'scope':'Discrete actual trajectory samples every 0.4s; exact closed visual CAD; includes adjacent and new-to-new moving bodies. Not swept clearance or manufacturing tolerances.'}
(DESIGN/'artifacts/trajectory_clearance.json').write_text(json.dumps(report,indent=2))

raise SystemExit(0 if report["passed"] else 1)
