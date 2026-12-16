from pathlib import Path
from copy import deepcopy
import sys,json,struct,hashlib,mujoco,numpy as np
root=Path(__file__).resolve().parents[2];P=Path(__file__).parent;sys.path.insert(0,str(root/'model_editor'))
from model import load_editor_configuration,save_preset
from runtime import EditorSession
from shell_geometry import shell_geom_info,bounds_for_geoms
from shell_inspection import export_snapshot,geometry_map
frames=json.loads((P/'reference-motion/frames.json').read_text())[0]
cfg=load_editor_configuration(root/'shark_duck_plush_v2/assembly/shark-shell-reference.json')
session=EditorSession(Path('D:/Microduck'),P/'integration-runtime')
try:
 sim=session.apply(cfg[0],colors=cfg[1],parts=cfg[2],servos=cfg[3],grasp=cfg[4])
 original_ids=shell_geom_info(sim.model,cfg[2]);by_part={info['part_id']:str(g) for g,info in original_ids.items()}
 transforms={'trunk_base':json.loads((P/'torso_final_transform.json').read_text()),'jaw_soft':json.loads((P/'head_final_transform.json').read_text())}
 feet=json.loads((P/'feet_fitted.json').read_text(encoding='utf-8'));transforms.update(feet['transforms'])
 geometry={}
 for name,file in [('head','head_final_meshes'),('torso','torso_final_meshes'),('feet','feet_fitted')]:
  data=json.loads((P/(file+'.json')).read_text(encoding='utf-8'));arrays=np.load(P/(data.get('arrays_file') or 'feet_fitted_meshes.npz'))
  for m in data['meshes']:geometry[m['id']]=(arrays[m['vertices']],arrays[m['faces']])
 furdata=json.loads((P/'fur_fitted.json').read_text(encoding='utf-8'));furarrays=np.load(P/furdata['arrays_file']);furgeom={m['id']:(furarrays[m['vertices']],furarrays[m['faces']]) for m in furdata['meshes']}
 folder=root/'shark_duck_plush_v2/assembly/wrapped-meshes';folder.mkdir(exist_ok=True)
 new=[];dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
 for old in cfg[2]:
  part=deepcopy(old);frame=frames[part['parent']];r=np.array(frame['rotation']);pos=np.array(frame['pos']);tr=transforms[part['parent']];scale=tr['scale'];shift=np.array(tr['translation_mm'])/1000
  gid=by_part[part['id']]
  if gid in geometry or part['id'] in furgeom:
   world,faces=furgeom[part['id']] if part['id'] in furgeom else geometry[gid];local=(world-pos)@r;lo=local.min(0);hi=local.max(0);tri=local[faces];normals=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]);lengths=np.linalg.norm(normals,axis=1);keep=lengths>1e-15;raw=np.zeros(np.count_nonzero(keep),dtype=dtype);raw['normal']=normals[keep]/lengths[keep,None];raw['vertices']=tri[keep]
   path=folder/(part['id']+'.stl');path.write_bytes(b'Fitted shell with real hollow cavity; local metres'.ljust(80,b' ')+struct.pack('<I',len(raw))+raw.tobytes())
   part.update(pos_mm=((lo+hi)*500).tolist(),size_mm=((hi-lo)*1000).tolist(),mesh_file=str(path),rot_deg=[0.,0.,0.])
  else:
   part['pos_mm']=(np.array(part['pos_mm'])*scale + r.T@((scale-1)*pos+shift)*1000).tolist();part['size_mm']=(np.array(part['size_mm'])*scale).tolist()
  part['shell_reference']=dict(pos_mm=part['pos_mm'].copy(),size_mm=part['size_mm'].copy(),origin_mm=(-r.T@pos*1000).tolist(),global_scale=100.,region_scale=100.)
  new.append(part)
 for extra in ['neck_sleeve_compact','leg_sleeves']:
  path=P/(extra+'.json')
  if not path.exists(): continue
  ed=json.loads(path.read_text(encoding='utf-8'));ea=np.load(P/ed['arrays_file'])
  for m in ed['meshes']:
   bid=mujoco.mj_name2id(sim.model,mujoco.mjtObj.mjOBJ_BODY,m['parent']);assert bid>=0
   r=sim.data.xmat[bid].reshape(3,3);pos=sim.data.xpos[bid];v=(ea[m['vertices']]-pos)@r;f=ea[m['faces']];lo=v.min(0);hi=v.max(0);tri=v[f];n=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]);length=np.linalg.norm(n,axis=1);keep=length>1e-15;raw=np.zeros(sum(keep),dtype=dtype);raw['normal']=n[keep]/length[keep,None];raw['vertices']=tri[keep]
   identifier=hashlib.sha256(('wrapped-'+m['name']).encode()).hexdigest()[:32];meshpath=folder/(identifier+'.stl');meshpath.write_bytes(b'Articulated hollow sleeve; local metres'.ljust(80,b' ')+struct.pack('<I',len(raw))+raw.tobytes())
   part=dict(id=identifier,name=m['name'],kind='mesh',parent=m['parent'],pos_mm=((lo+hi)*500).tolist(),size_mm=((hi-lo)*1000).tolist(),rot_deg=[0.,0.,0.],mass_g=0.,thickness_mm=1.,color=m.get('color','#D3AF65'),collision=False,mesh_file=str(meshpath),shell_region=m.get('region','head' if extra=='neck_sleeve_compact' else 'legs'),shell_layer='surface')
   part['shell_reference']=dict(pos_mm=part['pos_mm'].copy(),size_mm=part['size_mm'].copy(),origin_mm=(-r.T@pos*1000).tolist(),global_scale=100.,region_scale=100.);new.append(part)
 target=root/'shark_duck_plush_v2/assembly/shark-shell-wrapped.json';save_preset(target,cfg[0],cfg[1],new,cfg[3],cfg[4])
 oldmodel=sim.model;oldqpos=sim.data.qpos.copy();sim=session.apply(cfg[0],colors=cfg[1],parts=new,servos=cfg[3],grasp=cfg[4])
 np.testing.assert_array_equal(sim.data.qpos,oldqpos);
 for bid in range(oldmodel.nbody):
  name=oldmodel.body(bid).name;newbid=mujoco.mj_name2id(sim.model,mujoco.mjtObj.mjOBJ_BODY,name)
  assert newbid>=0
  np.testing.assert_array_equal(oldmodel.body_mass[bid],sim.model.body_mass[newbid])
  np.testing.assert_array_equal(oldmodel.body_inertia[bid],sim.model.body_inertia[newbid])
 assert abs(oldmodel.body_mass.sum()-sim.model.body_mass.sum())<1e-12
 for kind in ['robot','shell']:
  info=geometry_map(sim.model,new);lo,hi=bounds_for_geoms(sim.model,sim.data,[gid for gid,m in info.items() if m['kind']==kind]);print(kind,((hi-lo)*1000).tolist(),flush=True)
 old=json.loads((root/'artifacts/shell-inspection/proportional-report.json').read_text(encoding='utf-8'));poses=[{'name':p['name'],'qpos':p['qpos']} for p in old['poses']]
 export_snapshot(sim.model,new,poses,P/'integrated-motion')
 (P/'integrated-config.json').write_text(json.dumps(dict(preset=str(target),transforms=transforms,parts=len(new),unchanged_robot_mass_and_qpos=True),ensure_ascii=False,indent=2),encoding='utf-8')
 print('SAVED',target)
finally:session.close()
