"""V2 changes the physical joint tree, unchanged hardware CAD, and carrying frames.

Hardware mass is estimated component-by-component (XL330: manufacturer's 18 g).
This is an engineering concept and collision simulation, not production CAD.
"""
from pathlib import Path
import argparse,hashlib,json,sys,xml.etree.ElementTree as ET
import numpy as np
import mujoco,trimesh
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from reference_robot.build_model import vec,combine_inertias,box,cylinder,oval,rounded_box,rounded_panel,oval_loft

ROOT=Path('D:/Microduck');SOURCE=ROOT/'vendor/microduck_rl/src/mjlab_microduck/robot/microduck';OUTPUT=ROOT/'designs/mechanical_robot'
COLORS={'ivory':(.90,.875,.83,1),'lavender':(.66,.53,.75,1),'coral':(.96,.28,.19,1),'rubber':(.045,.05,.06,1),'metal':(.12,.13,.15,1),'lens':(.01,.025,.035,1),'glint':(.55,.67,.68,1)}
KEEP={'xl330','np_f970','lens','m12_lens_holder','speaker','elec_rpi_robot_hat_pcb','pcb__raspberry_pi_zero_2_w','seeed_bearing__configuration__22x16x4','seeed_bearing__configuration_default'}

def arr(s):return np.fromstring(s,sep=' ')
def Q(g):return trimesh.transformations.quaternion_matrix(arr(g.get('quat','1 0 0 0')))[:3,:3]
def qstr(R):
 T=np.eye(4);T[:3,:3]=R;return vec(trimesh.transformations.quaternion_from_matrix(T))
def solid_union(parts):
 m=trimesh.boolean.union(parts,engine='manifold');m.fix_normals();return m

def bar(a,b,width,depth,normal=(0,0,1)):
 a=np.asarray(a);b=np.asarray(b);v=b-a;length=np.linalg.norm(v);v/=length;n=np.asarray(normal,dtype=float);n-=v*np.dot(v,n);n/=np.linalg.norm(n);w=np.cross(n,v)
 mesh=box([0,0,0],[length,width,depth]);mesh.vertices=mesh.vertices@np.column_stack([v,w,n]).T+(a+b)/2;return mesh

def annulus(center,axis,outer=.012,inner=.0082,thickness=.0024,count=24):
 """Exact hollow ring represented by convex sector prisms for collision."""
 center=np.asarray(center);R=trimesh.geometry.align_vectors([0,0,1],axis)[:3,:3];pieces=[]
 for a,b in zip(np.linspace(0,2*np.pi,count+1)[:-1],np.linspace(0,2*np.pi,count+1)[1:]):
  p=np.array([[r*np.cos(t),r*np.sin(t),z] for z in [-thickness/2,thickness/2] for r in [inner,outer] for t in [a,b]])
  pieces.append(trimesh.convex.convex_hull(p@R.T+center))
 mesh=trimesh.creation.annulus(r_min=inner,r_max=outer,height=thickness,sections=count);mesh.vertices=mesh.vertices@R.T+center;return mesh,pieces

def cheek(a,b,z,width=.014,thick=.0024):
 """Two real bearing apertures joined by a straight load path."""
 a=np.array([a[0],a[1],z]);b=np.array([b[0],b[1],z]);v=(b-a)/np.linalg.norm(b-a)
 ra,ca=annulus(a,[0,0,1],.013,.0082,thick,16);rb,cb=annulus(b,[0,0,1],.013,.0082,thick,16)
 shaft=bar(a+v*.011,b-v*.011,width,thick)
 return solid_union([ra,rb,shaft]),ca+cb+[shaft]

class Builder:
 def __init__(self,output=OUTPUT,config=None):
  self.output=Path(output);self.output.mkdir(parents=True,exist_ok=True);self.meshdir=self.output/'assets';self.meshdir.mkdir(exist_ok=True)
  self.cfg=json.loads(Path(config or Path(__file__).with_name('config.json')).read_text(encoding='utf-8-sig'))
  self.source_hash=hashlib.sha256((SOURCE/'robot_groundcontact.xml').read_bytes()).hexdigest()
  self.robot=ET.parse(SOURCE/'robot_groundcontact.xml').getroot();self.robot.set('model','microduck_mechanical_v2');self.robot.find('compiler').set('meshdir',str(SOURCE/'assets'))
  self.asset=self.robot.find('asset');self.parts=[];self.hardware=[];self.joint_changes=[];self.mass_items={};self.transforms={};self.removed=[]
  self.bodies={b.get('name'):b for b in self.robot.findall('.//worldbody//body')}
  self.source_bodies={name:arr(b.get('pos','0 0 0')).copy() for name,b in self.bodies.items()}
  for name,color in COLORS.items():ET.SubElement(self.asset,'material',name='v2_'+name,rgba=vec(color),specular='.18',shininess='.25')
  self.source_model=mujoco.MjModel.from_xml_path(str(SOURCE/'scene.xml'));sd=mujoco.MjData(self.source_model);mujoco.mj_resetDataKeyframe(self.source_model,sd,self.source_model.key('STAND').id)
  self.targets={self.source_model.actuator(i).name:float(sd.ctrl[i]) for i in range(self.source_model.nu)}
  self.source_world={}
  mujoco.mj_forward(self.source_model,sd)
  for g in range(self.source_model.ngeom):
   if self.source_model.geom_group[g]!=2 or self.source_model.geom_type[g]!=mujoco.mjtGeom.mjGEOM_MESH:continue
   mid=self.source_model.geom_dataid[g];meshname=self.source_model.mesh(mid).name;a,n=self.source_model.mesh_vertadr[mid],self.source_model.mesh_vertnum[mid]
   verts=self.source_model.mesh_vert[a:a+n]@sd.geom_xmat[g].reshape(3,3).T+sd.geom_xpos[g]
   self.source_world.setdefault(meshname,[]).append(verts)
  for name,body in self.bodies.items():
   self.mass_items[name]=[]
   for geom in list(body.findall('geom')):
    if geom.get('class')!='visual' or geom.get('mesh') not in KEEP:
     if geom.get('class')=='visual':self.removed.append({'body':name,'mesh':geom.get('mesh')})
     body.remove(geom)
    else:
     geom.set('name',f"hw_{name}_{len(self.hardware)}");geom.set('material','v2_metal');geom.set('group','2');geom.attrib.pop('rgba',None)
     self.hardware.append({'body':name,'mesh':geom.get('mesh'),'geom':geom,'original_pos':geom.get('pos'),'original_quat':geom.get('quat')})
  self.mutate_kinematics();self.add_hardware_properties();self.update_inertials(temporary=True);self.forward()

 def set_body(self,name,pos):
  body=self.bodies[name];old=arr(body.get('pos','0 0 0'));body.set('pos',vec(pos))
  self.joint_changes.append({'body':name,'joint':body.find('joint').get('name'),'old_local_pos_m':old.tolist(),'new_local_pos_m':np.asarray(pos).tolist()})
 def shift_hw(self,body,predicate,delta):
  for h in self.hardware:
   if h['body']==body and predicate(h):h['geom'].set('pos',vec(arr(h['geom'].get('pos','0 0 0'))+delta))
 def mutate_kinematics(self):
  c=self.cfg
  for name,sgn in [('yaw2roll',1),('bearing_roll',-1)]:
   p=self.source_bodies[name].copy();p[1]=sgn*c['hip_yaw_half_spacing_mm']/1000;self.set_body(name,p)
  self.shift_hw('trunk_base',lambda h:h['mesh']=='xl330' or h['mesh'].startswith('seeed_bearing'),np.zeros(3))
  for h in self.hardware:
   if h['body']=='trunk_base' and (h['mesh']=='xl330' or h['mesh'].startswith('seeed_bearing')):
    p=arr(h['geom'].get('pos'));p[1]=np.sign(p[1])*c['hip_yaw_half_spacing_mm']/1000;h['geom'].set('pos',vec(p))
  for upper,hip,leg,ankle in [('upper_leg_left','hip_l','leg','ankle_left'),('upper_leg_right','hip_l_2','leg_2','ankle_right')]:
   old=self.source_bodies[upper];p=old.copy();p[0]=c.get('hip_pitch_parent_x_mm',30)/1000;p[2]=-.014;self.set_body(upper,p);self.shift_hw(hip,lambda h:True,p-old)
   p=self.source_bodies[leg].copy();p[:2]*=(c['thigh_axis_distance_mm']/1000)/np.linalg.norm(p[:2]);self.set_body(leg,p)
   delta=p-self.source_bodies[leg];self.shift_hw(upper,lambda h:np.linalg.norm(arr(h['geom'].get('pos'))[:2])>.03,delta)
   p=self.source_bodies[ankle].copy();p[:2]*=(c['shin_axis_distance_mm']/1000)/np.linalg.norm(p[:2]);self.set_body(ankle,p);self.shift_hw(leg,lambda h:True,p-self.source_bodies[ankle])
  p=self.source_bodies['neck'].copy();p[0]=c['neck_pitch_root_x_mm']/1000;p[2]=c.get('neck_pitch_root_z_mm',32.4215)/1000;self.set_body('neck',p)
  p=self.source_bodies['neck_pitch'].copy();p[1]=-c['neck_axis_distance_mm']/1000;self.set_body('neck_pitch',p)
  for h in self.hardware:
   if h['body']=='neck' and h['mesh']=='xl330':
    p=arr(h['geom'].get('pos'));distal=p[1]<-.02;p[1]=-c['neck_axis_distance_mm']/1000 if distal else 0;p[2]+=(-1 if distal else 1)*c['neck_motor_axial_stagger_mm']/2000;h['geom'].set('pos',vec(p))
   if h['body']=='jaw_soft' and h['mesh']=='speaker':
    h['geom'].set('pos',vec(arr(h['geom'].get('pos'))+[0,0,.0035]))
   if h['mesh']=='np_f970':
    # Cyclic permutation old trunk axes: old Y鈫抧ew X, old Z鈫抧ew Y, old X鈫抧ew Z.
    g=h['geom'];R=Q(g);old=self.hardware_mesh(h);center=old.bounds.mean(0);P=np.array([[0,1,0],[0,0,1],[1,0,0]],dtype=float)
    g.set('quat',qstr(P@R));g.set('pos',vec(P@arr(g.get('pos'))+np.asarray(c['battery_center_trunk_m'])-P@center))

 def hardware_mesh(self,h):
  mesh=trimesh.load_mesh(SOURCE/'assets'/(h['mesh']+'.stl'));g=h['geom'];mesh.vertices=mesh.vertices@Q(g).T+arr(g.get('pos','0 0 0'));return mesh
 def add_hardware_properties(self):
  for index,h in enumerate(self.hardware):
   mesh=self.hardware_mesh(h);bounds=mesh.bounds;size=mesh.extents;center=bounds.mean(0);name=h['mesh']
   mass=self.cfg['servo_mass_kg'] if name=='xl330' else self.cfg['battery_mass_kg_estimate'] if name=='np_f970' else .002 if name.startswith('seeed') else {'lens':.004,'m12_lens_holder':.004,'speaker':.006,'elec_rpi_robot_hat_pcb':.012,'pcb__raspberry_pi_zero_2_w':.010}.get(name,.003)
   # A box inertia is explicit and positive; CAD's visual material is not a weighed BOM.
   inertia=np.diag(mass/12*np.array([size[1]**2+size[2]**2,size[0]**2+size[2]**2,size[0]**2+size[1]**2]));self.mass_items[h['body']].append((mass,center,inertia))
   h['mass_kg']=mass;h['bounds_body_m']=bounds.tolist()
   if name in ['xl330','np_f970']:
    # Original CAD AABB at each hardware's own pose. No replacement/scaling of CAD.
    ET.SubElement(self.bodies[h['body']],'geom',name='v2_hw_proxy_'+str(index),type='box',pos=vec(center),size=vec(size/2),group='3',contype='4',conaffinity='5',rgba='.2 .6 .9 .25',density='0',friction='.8 .005 .0001')

 def forward(self):
  p=self.output/'working.xml';ET.ElementTree(self.robot).write(p,encoding='utf-8');self.model=mujoco.MjModel.from_xml_path(str(p));self.data=mujoco.MjData(self.model)
  for name,target in self.targets.items():self.data.qpos[self.model.joint(name).qposadr]=target
  self.data.qpos[2]=.15;mujoco.mj_forward(self.model,self.data)
  self.transforms={self.model.body(i).name:(self.data.xpos[i].copy(),self.data.xmat[i].reshape(3,3).copy()) for i in range(1,self.model.nbody)}
 def world(self,body,local):
  p,R=self.transforms[body];return np.asarray(local)@R.T+p
 def local(self,body,world):
  p,R=self.transforms[body];return (np.asarray(world)-p)@R
 def add(self,name,mesh,body,material='lavender',density=1250,colliders=None,group=2,local=True):
  mesh=mesh.copy()
  if not local:mesh.vertices=self.local(body,mesh.vertices)
  if not mesh.is_watertight or abs(mesh.volume)<1e-12:raise ValueError('Non-solid '+name)
  if mesh.volume<0:mesh.invert()
  mesh.density=density;mass=float(mesh.mass);self.mass_items[body].append((mass,mesh.center_mass.copy(),mesh.moment_inertia.copy()))
  path=self.meshdir/(name+'.obj');mesh.export(path);aname='v2_'+name;ET.SubElement(self.asset,'mesh',name=aname,file=str(path),smoothnormal='true')
  ET.SubElement(self.bodies[body],'geom',name=aname,type='mesh',mesh=aname,material='v2_'+material,group=str(group),contype='0',conaffinity='0',density='0')
  cn=[]
  for i,part in enumerate(colliders if colliders is not None else [mesh]):
   part=part.copy()
   if not local and colliders is not None:part.vertices=self.local(body,part.vertices)
   cpath=self.meshdir/(name+f'_col_{i}.obj');part.export(cpath);cname=aname+f'_col_{i}';ET.SubElement(self.asset,'mesh',name=cname,file=str(cpath))
   ET.SubElement(self.bodies[body],'geom',name=cname,type='mesh',mesh=cname,group='3',contype='4',conaffinity='5',density='0',rgba='.15 .7 .3 .25',friction='.8 .005 .0001');cn.append(cname)
  self.parts.append({'name':name,'body':body,'material':material,'mass_kg':mass,'density_kg_m3':density,'center_body_m':mesh.center_mass.tolist(),'bounds_body_m':mesh.bounds.tolist(),'visual_group':group,'collision_geoms':cn})
 def ring(self,name,center,axis,body,outer=.012,inner=.0082,thickness=.0024,material='lavender',clip=None):
  m,c=annulus(center,axis,outer,inner,thickness,16)
  if clip is not None:
   m=trimesh.boolean.intersection([m,clip],engine='manifold');c=[trimesh.boolean.intersection([v,clip],engine='manifold') for v in c];c=[v for v in c if len(v.faces) and abs(v.volume)>1e-12]
  self.add(name,m,body,material,density=2700 if material=='metal' else 1250,colliders=c)
 def shell(self,name,outer,inner,body,material='ivory',cutters=()):
  m=trimesh.boolean.difference([outer,inner]+list(cutters),engine='manifold');m.fix_normals();c=[]
  # Thin surface prisms preserve the open hollow cavity; implicit mesh hull does not.
  for t,n,a in zip(m.triangles,m.face_normals,m.area_faces):
   if a>2e-7:c.append(trimesh.convex.convex_hull(np.vstack([t,t-n*.0004])))
  self.add(name,m,body,material,colliders=c,group=1,local=False)

 def design_frames(self):
  for label,upper,lower,ankle in [('left','upper_leg_left','leg','ankle_left'),('right','upper_leg_right','leg_2','ankle_right')]:
   end=arr(self.bodies[lower].get('pos'));end2=arr(self.bodies[ankle].get('pos'))
   for side,z in [('bearing',-.0065),('motor',.030)]:
    m,c=cheek([0,0],end[:2],z);self.add(f'thigh_{label}_{side}_cheek',m,upper,colliders=c)
   # Outside motor case, twin shin cheek plates carry knee鈫抋nkle loads.
   for side,z in [('inside',-.038),('outside',.011)]:
    m,c=cheek([0,0],end2[:2],z,.010);self.add(f'shin_{label}_{side}_cheek',m,lower,'ivory',colliders=c)
   for part,body,e,zmin,zmax in [('thigh',upper,end,-.0065,.030),('shin',lower,end2,-.038,.011)]:
    v=e[:2]/np.linalg.norm(e[:2]);normal=np.array([-v[1],v[0]])
    for i,sign in enumerate([-1,1]):
     mid=e[:2]*(.60 if part=='thigh' else .36)+normal*sign*(.005 if part=='thigh' else .003)
     self.add(f'{part}_{label}_spacer_{i}',cylinder([*mid,(zmin+zmax)/2],[0,0,1],.0022,zmax-zmin),body,'metal',density=2700)
   # Case-side clamp pads join the unchanged ankle servo rear face to the shin cheek.
   u=end2[:2]/np.linalg.norm(end2[:2]);n=np.array([-u[1],u[0]])
   for side in [-1,1]:
    p=u*.032+n*side*.003
    pad=box([0,0,0],[.004,.0025,.011]);A=np.column_stack([np.r_[u,0],np.r_[n,0],[0,0,1]]);pad.vertices=pad.vertices@A.T+np.r_[p,.0055]
    self.add('shin_motor_mount_'+label+str(side),pad,lower,'ivory')
   # Ankle bearing support is replaced; boot meshes follow this moving foot body.
   self.ring('ankle_'+label+'_bearing_seat',[0,0,-.0335],[0,0,1],ankle,outer=.011,inner=.0076)
  # Compact yaw/roll brackets; paired cheeks straddle the retained servo.
  for side,body,hip,upper in [('left','yaw2roll','hip_l','upper_leg_left'),('right','bearing_roll','hip_l_2','upper_leg_right')]:
   for x in [-.011,.011]:self.add(f'hip_{side}_yaw_rail_{x}',box([x,0,.0205],[.0014,.022,.034]),body,'metal',density=2700)
   self.add('hip_'+side+'_yaw_cross',box([0,-.012,.0385],[.0222,.0026,.003]),body,'lavender')
   self.ring('hip_'+side+'_roll_seat',[0,.0145,.0125],[0,1,0],body,outer=.0145,inner=.01135,thickness=.004)
   for x in [-.011,.011]:self.add(f'hip_{side}_roll_seat_bridge_{x}',bar([x,.010,.0205],[x,.0145,.0205],.0012,.0012,[1,0,0]),body,'metal',density=2700)
   pitch=arr(self.bodies[upper].get('pos'))
   for y in [-.006,.006]:
    self.add(f'hip_{side}_pitch_fork_{y}',bar([0,y,.003],[pitch[0]-.0098,y,.003],.004,.003,[0,1,0]),hip,'lavender')
    self.add(f'hip_{side}_pitch_return_{y}',bar([pitch[0]-.0098,y,.003],[pitch[0]-.0098,y,pitch[2]],.0024,.003,[0,1,0]),hip,'lavender')
   self.ring('hip_'+side+'_pitch_seat',pitch+[-.0098,0,0],[1,0,0],hip)
   self.add('hip_'+side+'_pitch_cross',box([0,0,.0055],[.006,.021,.003]),hip,'lavender')
  # Chassis side rails avoid the yaw motor and battery envelopes.
  for y in [-.037,.037]:self.add('pelvis_side_'+str(y),box([-.008,y,.006],[.073,.003,.013]),'trunk_base','lavender')
  for x in [-.019,.029]:self.add('pelvis_cross_'+str(x),box([x-.002 if x<0 else x,0,.0005],[.003,.077,.004]),'trunk_base','lavender')
  for y in [-.022,.022]:self.ring('pelvis_yaw_seat_'+str(y),[.006,y,-.0065],[0,0,1],'trunk_base')
  for side in [-1,1]:
   self.add('pelvis_yaw_pillar_'+str(side),bar([.006,side*.0345,-.0065],[.006,side*.0345,.002],.002,.002,[1,0,0]),'trunk_base','lavender')
   self.add('pelvis_yaw_tie_'+str(side),bar([.006,side*.0345,.002],[.006,side*.037,.002],.002,.002,[1,0,0]),'trunk_base','lavender')
  battery=next(h for h in self.hardware if h['mesh']=='np_f970');b=np.asarray(battery['bounds_body_m']);c=b.mean(0)
  self.add('battery_tray_floor',box([c[0],0,b[0,2]-.002],[b[1,0]-b[0,0]+.004,b[1,1]-b[0,1]+.004,.0024]),'trunk_base','ivory')
  for y in [-1,1]:self.add('battery_tray_lip_'+str(y),box([c[0],y*(b[1,1]+.0016),c[2]],[b[1,0]-b[0,0]+.003,.0024,b[1,2]-b[0,2]+.003]),'trunk_base','lavender')
  for x in [b[0,0]-.0016,b[1,0]+.0016]:self.add('battery_tray_end_'+str(x),box([x,0,c[2]],[.0024,b[1,1]*2+.004,.010]),'trunk_base','lavender')
  # Short neck uses 34 mm axial stagger, necessitating real extension bearing seats.
  for z in [-.0195,.0485]:
   m,c=cheek([0,0],[0,-.028],z,.012);self.add('neck_fork_cheek_'+str(z),m,'neck','lavender',colliders=c)
  for x in [-.0125,.0125]:
   if x<0:
    # Route this spacer around the head-pitch bridge's circular sweep.
    segments=[box([x,-.014,-.00625],[.0025,.006,.0265]),box([x,-.014,.03525],[.0025,.006,.0265]),box([x,.012,.0145],[.0025,.006,.015]),box([x,-.001,.007],[.0025,.032,.0025]),box([x,-.001,.022],[.0025,.032,.0025])]
    self.add('neck_fork_spacer_'+str(x),solid_union(segments),'neck','metal',density=2700,colliders=segments)
   else:self.add('neck_fork_spacer_'+str(x),box([x,-.014,.0145],[.0025,.006,.068]),'neck','metal',density=2700)
   for z in [-.0195,.0485]:self.add(f'neck_spacer_tab_{x}_{z}',box([x/2,-.014,z],[abs(x)+.0025,.006,.0024]),'neck','lavender')
  self.ring('neck_base_axial_extension',[0,0,-.0095],[0,0,1],'neck',outer=.003,inner=.0015,thickness=.0184,material='metal')
  self.ring('neck_distal_axial_extension',[0,-.028,.0385],[0,0,1],'neck',outer=.003,inner=.0015,thickness=.0184,material='metal')
  self.ring('neck_base_adapter_flange',[0,0,-.0195],[0,0,1],'neck',outer=.0095,inner=.0015,thickness=.0024,material='metal')
  self.ring('neck_distal_adapter_flange',[0,-.028,.0485],[0,0,1],'neck',outer=.0095,inner=.0015,thickness=.0024,material='metal')
  # Head pitch/yaw adapter is new, rather than stranded source neck CAD.
  self.add('head_pitch_bridge',bar([-.014,0,-.0145],[-.014,.019,-.0145],.010,.003,[1,0,0]),'neck_pitch','lavender')
  self.ring('head_yaw_seat',[0,.0187931,-.0145],[0,1,0],'neck_pitch',outer=.0145,inner=.01135,thickness=.004)
  for x in [-.012,.012]:self.add('head_yaw_motor_rail_'+str(x),box([x,-.00925,.020],[.0025,.0255,.032]),'yaw_roll_motion','lavender')
  for x in [-.018,.016]:
   self.ring('head_roll_seat_'+str(x),[x,0,.0145],[1,0,0],'yaw_roll_motion',outer=.0145,inner=.01135,thickness=.004,clip=box([0,-.04465,.05155],[.2,.1107,.0969]))
   self.add('head_roll_tie_'+str(x),cylinder([(x+np.sign(x)*.012)/2,-.0145,.0145],[1,0,0],.0018,abs(x-np.sign(x)*.012)+.002),'yaw_roll_motion','metal',density=2700)
  self.add('head_yaw_crossbar',box([0,-.018,.033],[.026,.004,.003]),'yaw_roll_motion','lavender')
  # New internal head frame supports retained electronics and both head CAD motors.
  for y in [-.028,.043]:self.add('head_internal_rail_'+str(y),box([.001,y,-.005],[.028,.0025,.079]),'jaw_soft','ivory')
  for z in [-.045,.032]:self.add('head_internal_cross_'+str(z),box([.001,.007,z],[.028,.074,.0025]),'jaw_soft','ivory')

 def design_covers(self):
  t=self.cfg['shell_wall_mm']/1000
  # Head is sized in the rebuilt pose around all retained source head equipment.
  head_cloud=[]
  for body in ['jaw_soft','yaw_roll_motion']:
   for h in self.hardware:
    if h['body']==body:head_cloud.append(self.world(body,self.hardware_mesh(h).vertices))
  v=np.vstack(head_cloud);bounds=np.array([v.min(0),v.max(0)]);center=bounds.mean(0);size=np.maximum(bounds[1]-bounds[0]+[.012,.020,.015],[.102,.108,.062]);size[1]=max(size[1],.116)
  outer=rounded_box(center,size,.022,subdivisions=1);inner=rounded_box(center,size-2*t,.0208,subdivisions=1)
  opening=box([center[0]-.005,center[1],bounds[0,2]-.007],[.090,.084,.032])
  self.shell('head_shell',outer,inner,'jaw_soft',cutters=[opening]);self.head_bounds=outer.bounds
  for s,label in [(1,'left'),(-1,'right')]:
   p=center+np.array([-.012,s*(size[1]/2+.0005),0]);self.add('head_side_panel_'+label,rounded_panel(p,[.047,.027],.007,.001),'jaw_soft','lavender',colliders=[],group=1,local=False)
   eye=center+np.array([size[0]/2+.001,s*.027,.000]);self.add('eye_'+label,cylinder(eye,[1,0,0],.0115,.003),'jaw_soft','lens',colliders=[],group=1,local=False)
   self.add('eye_glint_'+label,oval(eye+[.002,-.002,.003],[.0008,.002,.002]),'jaw_soft','glint',colliders=[],group=1,local=False)
  self.add('chin_pad',rounded_box(center+[size[0]/2-.002,0,-size[2]/2+.008],[.007,.053,.008],.002,1),'jaw_soft','coral',density=1100,group=1,local=False)
  # Open chest/back guards are individual convex ribs, leaving the hip/neck sweep open.
  base=self.transforms['trunk_base'][0]
  for s,label in [(1,'left'),(-1,'right')]:
   self.add('body_side_guard_'+label,rounded_box(base+[-.017,s*.041,.022],[.069,.004,.030],.0015,1),'trunk_base','ivory',group=1,local=False)
  self.add('chest_panel',rounded_box(base+[.025,0,.010],[.004,.052,.019],.0015,1),'trunk_base','lavender',group=1,local=False)
  # Soles follow actual new ankle poses; the old floor location is never copied.
  self.sole_world=[]
  for label,ankle in [('left','ankle_left'),('right','ankle_right')]:
   gi=next(i for i in range(self.source_model.ngeom) if self.source_model.geom_group[i]==2 and self.source_model.mesh(self.source_model.geom_dataid[i]).name=='sole_'+label)
   mid=self.source_model.geom_dataid[gi];a,n=self.source_model.mesh_vertadr[mid],self.source_model.mesh_vertnum[mid]
   old=self.source_model.mesh_vert[a:a+n];rot=np.zeros(9);mujoco.mju_quat2Mat(rot,self.source_model.geom_quat[gi]);old=old@rot.reshape(3,3).T+self.source_model.geom_pos[gi];world=self.world(ankle,old)
   b=np.array([world.min(0),world.max(0)]);fc=b.mean(0);fc[2]=b[0,2]+.004
   sole=oval_loft(fc,.034,.028,[(-.004,.88),(-.002,1),(.004,1)]);self.add('sole_'+label,sole,ankle,'rubber',density=1100,group=2,local=False);self.sole_world.append(sole.bounds)
   # A three-sided rounded toe cap avoids the open ankle motor well.
   toe=rounded_box(fc+[.023,0,.008],[.018,.048,.012],.005,1);self.add('foot_toe_'+label,toe,ankle,'ivory',group=1,local=False)
   for s in [-1,1]:self.add('foot_rim_'+label+str(s),rounded_box(fc+[0,s*.024,.002],[.048,.003,.003],.001,1),ankle,'coral',density=1100,group=1,local=False)
   # Two local struts join the actual bearing ring to the boot floor.
   anchor=self.world(ankle,[0,0,-.0335]);footpoint=fc+[0,0,.004]
   for s in [-1,1]:
    a=anchor+[s*.010,0,0];elbow=anchor+[s*.024,0,0];b=footpoint+[s*.024,0,0]
    self.add('ankle_boot_outrigger_'+label+str(s),bar(a,elbow,.005,.0025,[0,1,0]),ankle,'ivory',group=2,local=False)
    self.add('ankle_boot_strut_'+label+str(s),bar(elbow,b,.005,.0025,[1,0,0]),ankle,'ivory',group=2,local=False)

 def update_inertials(self,temporary=False):
  for name,items in self.mass_items.items():
   if not items:items=[(.0001,np.zeros(3),np.eye(3)*1e-9)] if temporary else []
   if not items:raise ValueError('No physical mass for '+name)
   m,c,I=combine_inertias(items)
   if np.linalg.eigvalsh(I).min()<=0:raise ValueError('Invalid inertia '+name)
   target=self.bodies[name];i=target.find('inertial')
   if i is None:i=ET.SubElement(target,'inertial')
   i.attrib.clear();i.set('mass',str(m));i.set('pos',vec(c));i.set('fullinertia',vec([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]))
 def save(self):
  self.update_inertials();height=.15-min(b[0,2] for b in self.sole_world)+.001;self.bodies['trunk_base'].set('pos',vec([0,0,height]))
  ET.indent(self.robot);ET.ElementTree(self.robot).write(self.output/'robot.xml',encoding='utf-8',xml_declaration=True)
  scene=ET.parse(SOURCE/'scene.xml').getroot();scene.find('include').set('file','robot.xml');scene.remove(scene.find('keyframe'))
  ground=scene.find(".//material[@name='groundplane']");ground.attrib.pop('texture',None);ground.set('rgba','.88 .89 .90 1');ground.set('reflectance','.05')
  sky=scene.find(".//texture[@type='skybox']");sky.set('rgb1','.96 .97 .98');sky.set('rgb2','.92 .94 .97');scene.find('visual/rgba').set('haze','.93 .95 .97 1')
  ET.SubElement(scene.find('worldbody'),'light',name='v2_fill',pos='1 -2 2',dir='-1 2 -2',diffuse='.4 .4 .4',castshadow='false')
  ET.indent(scene);path=self.output/'scene.xml';ET.ElementTree(scene).write(path,encoding='utf-8',xml_declaration=True)
  m=mujoco.MjModel.from_xml_path(str(path));d=mujoco.MjData(m)
  for name,value in self.targets.items():d.qpos[m.joint(name).qposadr]=value
  d.qpos[2]=height;mujoco.mj_forward(m,d)
  hw=[{k:v for k,v in h.items() if k!='geom'}|{'new_pos':h['geom'].get('pos'),'new_quat':h['geom'].get('quat')} for h in self.hardware]
  report={'name':self.cfg['name'],'source_sha256':self.source_hash,'joint_changes':self.joint_changes,'config':self.cfg,'initial_root_height_m':height,'default_motor_targets_by_name':self.targets,'initial_qpos':d.qpos.tolist(),'actuators':m.nu,'servo_cad_instances':15,'hardware':hw,'total_mass_kg':float(m.body_mass.sum()),'mechanism':'New 54 mm thigh and 52 mm shin, 28 mm axially staggered neck, widened pelvis, relocated transverse battery tray, double-sided bored bearing frames. Fourteen source drive axes and limits retained.','mass_assumption':'New component mass model: XL330 18 g each; battery 110 g estimate; bearings/electronics estimated individually; new plastic 1250 kg/m3, spacers 2700 kg/m3, elastomer 1100 kg/m3. Hardware box inertias and CAD part volume inertias combined by parallel-axis theorem. Not measured mass or certified manufacturing CAD.','collision_assumption':'New structural pieces use convex ring sectors and rails; hollow head uses thin triangle prisms with open neck aperture. Motor and battery case AABBs collide with non-adjacent bodies and floor. MuJoCo default adjacent-body filtering remains. No global self-collision exclusions. Local hardware AABBs are conservative and may report false positives at mounting interfaces; screw/bearing/electronics collisions are not fully covered. Full motion clearance and cable routing remain to be evaluated.','removed_source_visual_parts':self.removed,'visual_groups':{'shells':1,'structure_and_hardware':2,'collision':3},'standing_contact_count_before_dynamics':int(d.ncon)}
  (self.output/'mechanical_changes.json').write_text(json.dumps(report,indent=2),encoding='utf-8');(self.output/'parts.json').write_text(json.dumps({'parts':self.parts,'hardware':hw,'mass_assumption':report['mass_assumption'],'total_mass_kg':report['total_mass_kg']},indent=2),encoding='utf-8')
  print(f'Built V2: {len(self.parts)} new parts, {m.nu} driven joints, {len(self.joint_changes)} changed joint positions, {m.body_mass.sum()*1000:.1f} g, initial root {height:.6f} m, standing contacts {d.ncon}')
  return path

def build(output=OUTPUT,config=None):
 b=Builder(output,config);b.design_frames();b.design_covers();return b.save()
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=OUTPUT);p.add_argument('--config',type=Path);a=p.parse_args();build(a.output,a.config)







