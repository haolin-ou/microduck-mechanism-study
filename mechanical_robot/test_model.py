"""Geometry-level regression tests; accepts --model to demonstrate pre-change failure."""
from pathlib import Path
import argparse,hashlib,json,unittest,xml.etree.ElementTree as ET
import numpy as np
import mujoco
SOURCE=Path('D:/Microduck/vendor/microduck_rl/src/mjlab_microduck/robot/microduck')
parser=argparse.ArgumentParser();parser.add_argument('--model',type=Path,default=Path('D:/Microduck/designs/mechanical_robot/scene.xml'));args,remaining=parser.parse_known_args()
class MechanicalModelTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cls.m=mujoco.MjModel.from_xml_path(str(args.model));cls.src=mujoco.MjModel.from_xml_path(str(SOURCE/'scene.xml'))
 def test_actual_thigh_pivot_spacing(self):
  for name in ['leg','leg_2']:self.assertAlmostEqual(np.linalg.norm(self.m.body(name).pos[:2]),.054,places=6)
 def test_actual_shin_pivot_spacing(self):
  for name in ['ankle_left','ankle_right']:self.assertAlmostEqual(np.linalg.norm(self.m.body(name).pos[:2]),.052,places=6)
 def test_shortened_neck_axis_distance(self):self.assertAlmostEqual(abs(self.m.body('neck_pitch').pos[1]),.028,places=7)
 def test_at_least_six_real_local_joint_positions_changed(self):
  changed=sum(not np.allclose(self.m.body(self.src.body(i).name).pos,self.src.body_pos[i]) for i in range(2,self.src.nbody))
  self.assertGreaterEqual(changed,6)
 def test_preserved_fourteen_drives_and_limits(self):
  self.assertEqual(self.m.nu,14)
  for i in range(14):
   name=self.src.actuator(i).name;self.assertEqual(self.m.actuator(i).name,name)
   np.testing.assert_allclose(self.m.joint(name).axis,self.src.joint(name).axis)
   np.testing.assert_allclose(self.m.joint(name).range,self.src.joint(name).range)
 def test_motor_mesh_not_rescaled(self):
  a,n=self.m.mesh('xl330').vertadr[0],self.m.mesh('xl330').vertnum[0];b,k=self.src.mesh('xl330').vertadr[0],self.src.mesh('xl330').vertnum[0];np.testing.assert_allclose(self.m.mesh_vert[a:a+n],self.src.mesh_vert[b:b+k])
  mid=self.m.mesh('xl330').id;self.assertEqual(np.sum((self.m.geom_dataid==mid)&(self.m.geom_group==2)),15)
 def test_positive_body_mass_and_inertia(self):
  self.assertTrue(np.all(self.m.body_mass[1:]>0));self.assertTrue(np.all(self.m.body_inertia[1:]>0))
 def test_no_initial_nonadjacent_penetration(self):
  report=json.loads((args.model.parent/'mechanical_changes.json').read_text());d=mujoco.MjData(self.m);d.qpos[:]=report['initial_qpos'];mujoco.mj_forward(self.m,d)
  bad=[(self.m.geom(c.geom1).name,self.m.geom(c.geom2).name,c.dist) for c in d.contact if c.dist<-.0001]
  self.assertEqual(bad,[])
 def test_neck_frame_clears_actual_motor_cad(self):
  import trimesh
  root=ET.parse(args.model.parent/'robot.xml');motors=[]
  for g in root.findall(".//body[@name='neck']/geom"):
   if g.get('mesh')!='xl330':continue
   h=trimesh.load_mesh(SOURCE/'assets/xl330.stl');h.vertices=h.vertices@trimesh.transformations.quaternion_matrix(np.fromstring(g.get('quat'),sep=' '))[:3,:3].T+np.fromstring(g.get('pos'),sep=' ');motors.append(h)
  parts=json.loads((args.model.parent/'parts.json').read_text())['parts']
  for p in parts:
   if p['body']!='neck':continue
   frame=trimesh.load_mesh(args.model.parent/'assets'/(p['name']+'.obj'))
   for h in motors:
    if np.any(frame.bounds[1]<h.bounds[0]) or np.any(h.bounds[1]<frame.bounds[0]):continue
    intersection=trimesh.boolean.intersection([frame,h],engine='manifold',check_volume=False)
    self.assertLess(abs(intersection.volume)*1e9,1.,p['name']+' penetrates motor CAD')
 def test_exact_standing_cad_including_adjacent_bodies(self):
  import trimesh
  d=mujoco.MjData(self.m);d.qpos[:]=json.loads((args.model.parent/'mechanical_changes.json').read_text())['initial_qpos'];mujoco.mj_forward(self.m,d);objects=[];bad=[]
  for g in range(self.m.ngeom):
   if self.m.geom_group[g] not in (1,2) or self.m.geom_type[g]!=mujoco.mjtGeom.mjGEOM_MESH:continue
   mid=self.m.geom_dataid[g];va,vn=self.m.mesh_vertadr[mid],self.m.mesh_vertnum[mid];fa,fn=self.m.mesh_faceadr[mid],self.m.mesh_facenum[mid]
   mesh=trimesh.Trimesh(self.m.mesh_vert[va:va+vn]@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g],self.m.mesh_face[fa:fa+fn],process=True)
   name=self.m.geom(g).name;objects.append((name,self.m.body(self.m.geom_bodyid[g]).name,self.m.mesh(mid).name,mesh))
  for i,(an,ab,am,a) in enumerate(objects):
   for bn,bb,bm,b in objects[i+1:]:
    ah=an.startswith('hw_');bh=bn.startswith('hw_')
    relevant=(ah!=bh) or (am=='xl330' and bm=='xl330') or (not ah and not bh and ab!=bb)
    if not relevant or np.any(a.bounds[1]<=b.bounds[0]) or np.any(b.bounds[1]<=a.bounds[0]):continue
    result=trimesh.boolean.intersection([a,b],engine='manifold',check_volume=False);vol=abs(result.volume)*1e9 if len(result.faces) else 0
    if vol>1:bad.append((an,bn,round(vol,2)))
  self.assertEqual(bad,[],str(bad))
 def test_spacers_join_both_cheeks(self):
  import trimesh
  for label in ['left','right']:
   for part,cheeks in [('thigh',['bearing','motor']),('shin',['inside','outside'])]:
    for n in [0,1]:
     spacer=trimesh.load_mesh(args.model.parent/'assets'/f'{part}_{label}_spacer_{n}.obj')
     for side in cheeks:
      cheek=trimesh.load_mesh(args.model.parent/'assets'/f'{part}_{label}_{side}_cheek.obj')
      overlap=trimesh.boolean.intersection([spacer,cheek],engine='manifold',check_volume=False)
      self.assertGreater(abs(overlap.volume)*1e9,1,f'{part}_{label}_spacer_{n} floats from {side}')
 def test_load_bearing_parts_connected_within_each_body(self):
  import trimesh,manifold3d
  from collections import defaultdict
  parts=json.loads((args.model.parent/'parts.json').read_text())['parts'];groups=defaultdict(list)
  for p in parts:
   if p['visual_group']!=2:continue
   mesh=trimesh.load_mesh(args.model.parent/'assets'/(p['name']+'.obj'));solid=manifold3d.Manifold(manifold3d.Mesh(vert_properties=mesh.vertices.astype(np.float32),tri_verts=mesh.faces.astype(np.uint32)));groups[p['body']].append((p['name'],solid))
  failed=[]
  for body,parts in groups.items():
   connected={0}
   while True:
    old=len(connected)
    for i,(_,a) in enumerate(parts):
     if i in connected:continue
     if any(a.min_gap(parts[j][1],.001)<.00005 for j in connected):connected.add(i)
    if len(connected)==old:break
   if len(connected)!=len(parts):failed.append((body,[parts[i][0] for i in range(len(parts)) if i not in connected]))
  self.assertEqual(failed,[],str(failed))
 def test_shin_clamps_contact_motor_case(self):
  import trimesh,manifold3d
  xml=ET.parse(args.model.parent/'robot.xml')
  for label,body in [('left','leg'),('right','leg_2')]:
   g=xml.find(f".//body[@name='{body}']/geom[@mesh='xl330']");h=trimesh.load_mesh(SOURCE/'assets/xl330.stl');h.vertices=h.vertices@trimesh.transformations.quaternion_matrix(np.fromstring(g.get('quat'),sep=' '))[:3,:3].T+np.fromstring(g.get('pos'),sep=' ')
   solid=manifold3d.Manifold(manifold3d.Mesh(vert_properties=h.vertices.astype(np.float32),tri_verts=h.faces.astype(np.uint32)))
   for side in [-1,1]:
    p=trimesh.load_mesh(args.model.parent/'assets'/f'shin_motor_mount_{label}{side}.obj');pad=manifold3d.Manifold(manifold3d.Mesh(vert_properties=p.vertices.astype(np.float32),tri_verts=p.faces.astype(np.uint32)))
    self.assertLess(solid.min_gap(pad,.01),.00005,'Clamp must meet actual case, not overall horn AABB')
 def test_recorded_motion_interface_clearance(self):
  import trimesh
  cfg=json.loads(Path(__file__).with_name('config.json').read_text(encoding='utf-8'));d=mujoco.MjData(self.m);bad=[]
  for sample in cfg.get('swept_regression_samples',[]):
   d.qpos[:]=sample['qpos'];mujoco.mj_forward(self.m,d)
   for an,bn in sample['pairs']:
    meshes=[]
    for name in [an,bn]:
     g=self.m.geom(name).id;mid=self.m.geom_dataid[g];va,vn=self.m.mesh_vertadr[mid],self.m.mesh_vertnum[mid];fa,fn=self.m.mesh_faceadr[mid],self.m.mesh_facenum[mid]
     meshes.append(trimesh.Trimesh(self.m.mesh_vert[va:va+vn]@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g],self.m.mesh_face[fa:fa+fn],process=True))
    overlap=trimesh.boolean.intersection(meshes,engine='manifold',check_volume=False);vol=abs(overlap.volume)*1e9 if len(overlap.faces) else 0
    if vol>1:bad.append((sample['scenario'],sample['sample'],an,bn,round(vol,2)))
  self.assertEqual(bad,[],str(bad))
 def test_source_unchanged(self):
  report=args.model.parent/'mechanical_changes.json'
  if not report.exists():self.skipTest('Design report has not been generated')
  self.assertEqual(json.loads(report.read_text())['source_sha256'],hashlib.sha256((SOURCE/'robot_groundcontact.xml').read_bytes()).hexdigest())
if __name__=='__main__':unittest.main(argv=['test_model.py']+remaining)







