from pathlib import Path
import sys,json
import mujoco,numpy as np
from scipy.optimize import minimize_scalar
sys.path.insert(0,str(Path(__file__).resolve().parent))
from runtime import MechanicalSimulation,DESIGN
from clearance import check
s=MechanicalSimulation();m=s.model;d=s.data
base=d.qpos.copy();names=s.joint_names;idx=dict(zip(names,s.policy.joint_qpos_indices));j=m.joint('left_ankle').id
foot_x=float(d.xanchor[j,0]);foot_z=float(d.xanchor[j,2])
print('base',dict(zip(names,base[s.policy.joint_qpos_indices].tolist())), 'ankle',foot_x,foot_z,flush=True)
results=[]
for knee in [.3,.6,.9,1.2,1.5]:
 def pose(hip, neck=-.15,head=.65):
  d.qpos[:]=base
  for name,value in dict(left_hip_pitch=hip,left_knee=knee,left_ankle=knee-hip,right_hip_pitch=-hip,right_knee=-knee,right_ankle=hip-knee,neck_pitch=neck,head_pitch=head).items():d.qpos[idx[name]]=value
  mujoco.mj_forward(m,d)
 def error(hip):
  pose(hip)
  return (d.xanchor[j,0]-foot_x)**2
 opt=minimize_scalar(error,bounds=(-.5,1.5),method='bounded',options={'xatol':1e-8})
 pose(opt.x)
 dz=foot_z-d.xanchor[j,2];d.qpos[2]+=dz;mujoco.mj_forward(m,d)
 cs=[dict(a=m.geom(c.geom1).name,b=m.geom(c.geom2).name,dist=float(c.dist)) for c in d.contact if c.dist<-.0001 and m.geom_bodyid[c.geom1] and m.geom_bodyid[c.geom2]]
 row=dict(knee=knee,hip=float(opt.x),ankle=float(knee-opt.x),root_z=float(d.qpos[2]),com=d.subtree_com[s.trunk_id].tolist(),qpos=d.qpos.tolist(),contacts=cs)
 row['cad']=check(m,d)
 print(json.dumps({k:v for k,v in row.items() if k!='qpos'}),flush=True)
 results.append(row)
(DESIGN/'artifacts/fold_candidates.json').write_text(json.dumps(results,indent=2))
