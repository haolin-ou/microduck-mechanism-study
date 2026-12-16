"""Verify the fitted visual shell against the real simulator and source file."""
from pathlib import Path
import sys,json,tempfile,contextlib,io,hashlib,numpy as np,mujoco
from PIL import Image
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'assembly'
sys.path.insert(0,str(ROOT.parent/'model_editor'))
import model
from runtime import EditorSession
from grasp_config import defaults
cfg=model.load_editor_configuration(OUT/'shark-shell.json')
manifest=json.loads((OUT/'manifest.json').read_text(encoding='utf-8'))
assert hashlib.sha256((ROOT/'output/shark_duck_plush_v2.blend').read_bytes()).hexdigest()==manifest['source_sha256']
assert len(cfg[2])==24 and all(p['mass_g']==0 and not p['collision'] for p in cfg[2])
report={'source_unchanged':True,'parts':len(cfg[2]),'actuators':14,'shell_mass_g':0}
with tempfile.TemporaryDirectory() as work:
 session=EditorSession(Path('D:/Microduck'),Path(work))
 try:
  with contextlib.redirect_stdout(io.StringIO()):base=session.apply(model.defaults())
  for _ in range(150):base.step()
  for _ in range(300):base.step((.4,0,0))
  baseline_qpos=base.data.qpos.copy();baseline_mass=float(base.model.body_mass.sum());base_nq=base.model.nq
  with contextlib.redirect_stdout(io.StringIO()):sim=session.apply(cfg[0],parts=cfg[2])
  assert sim.model.nu==14 and sim.model.nq==base_nq
  assert abs(float(sim.model.body_mass.sum())-baseline_mass)<1e-10
  for _ in range(150):sim.step()
  origin=sim.data.qpos[:2].copy()
  for _ in range(300):sim.step((.4,0,0))
  np.testing.assert_allclose(sim.data.qpos,baseline_qpos,atol=1e-10)
  assert sim.uprightness()>.9 and sim.data.qpos[0]-origin[0]>.2
  report.update(original_dynamics_identical=True,robot_mass_g=baseline_mass*1000,size_mm=session.summary['size_mm'].tolist(),walk_displacement_m=(sim.data.qpos[:2]-origin).tolist())
  with contextlib.redirect_stdout(io.StringIO()):sim=session.apply(cfg[0],parts=cfg[2],grasp=defaults()|{'enabled':True})
  g=sim.grasp;g.pickup()
  for _ in range(500):sim.step()
  assert g.held,g.status
  sim.model.vis.global_.offwidth=1000;sim.model.vis.global_.offheight=800
  renderer=mujoco.Renderer(sim.model,800,1000);cam=mujoco.MjvCamera();cam.distance=.77;cam.azimuth=155;cam.elevation=-9;cam.lookat[:]=[.025,0,.2]
  opt=mujoco.MjvOption();opt.geomgroup[3]=0;opt.sitegroup[:]=0
  renderer.update_scene(sim.data,camera=cam,scene_option=opt);Image.fromarray(renderer.render()).save(OUT/'holding-preview.png')
  g.configure_motion(g.settings|{'yaw_deg':30.,'head_deg':-10.});g.manual()
  for _ in range(250):sim.step()
  assert sim.uprightness()>.7 and g.held
  renderer.update_scene(sim.data,camera=cam,scene_option=opt);Image.fromarray(renderer.render()).save(OUT/'head-turn-preview.png')
  g.configure_motion(g.settings|{'yaw_deg':0.,'head_deg':0.});g.manual()
  for _ in range(200):sim.step()
  for _ in range(300):sim.step((.34,0,0))
  assert sim.uprightness()>.7 and g.held
  report.update(grasp_pickup=True,grasp_head_turn=True,grasp_walking=True,carry_upright=float(sim.uprightness()))
  renderer.close()
 finally:session.close()
(OUT/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(report,ensure_ascii=False))
