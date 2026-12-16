"""Original ONNX + BAM CPU MicroDuck shell experiment; no base pose forcing."""
from __future__ import annotations
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'third_party' / 'bam'))
import numpy as np
import mujoco
import onnxruntime as ort
from bam.model import load_model
from bam.mujoco import MujocoController
DEFAULT_SOURCE=ROOT/'sources/model'
DEFAULT_POLICY=ROOT/'sources/policy/hf-policies-v5-velstand.onnx'
SHELL_INITIAL=dict(mass_g=20.,size_mm=[88.,88.,66.],pos_mm=[-6.,0.,14.],thickness_mm=2.)
HOME=np.array([0,-.0873,-.4579,-.0049,.4530,.3491,.3491,0,0,0,.0873,.4579,.0049,-.4530])
DT=.005
CONTROL_DT=.02

def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def build_model(source=DEFAULT_SOURCE,shell=None):
    source=Path(source)
    tree=ET.fromstring((source/'robot_allcollisions.xml').read_text(encoding='utf8'))
    tree.find('compiler').set('meshdir','')
    ET.SubElement(tree,'option',timestep=str(DT),gravity='0 0 -9.81')
    world=tree.find('worldbody')
    ET.SubElement(world,'geom',name='floor',type='plane',size='0 0 .05',rgba='.25 .3 .35 1',friction='1 .005 .0001')
    ET.SubElement(world,'light',pos='0 -1 3',dir='0 0 -1',diffuse='.8 .8 .8')
    if shell:
        dims=np.array(shell['size_mm'])/1000; thick=shell['thickness_mm']/1000
        if shell['mass_g']<=0 or thick<=0 or np.min(dims)<=2*thick: raise ValueError('Invalid shell')
        body=ET.SubElement(world.find("body[@name='trunk_base']"),'body',name='test_shell',pos=' '.join(map(str,np.array(shell['pos_mm'])/1000)))
        x,y,z=dims
        panels=[('top',[x,y,thick],[0,0,(z-thick)/2]),
                ('front',[thick,y,z-thick],[(x-thick)/2,0,-thick/2]),
                ('back',[thick,y,z-thick],[-(x-thick)/2,0,-thick/2]),
                ('left',[x-2*thick,thick,z-thick],[0,(y-thick)/2,-thick/2]),
                ('right',[x-2*thick,thick,z-thick],[0,-(y-thick)/2,-thick/2])]
        volume=sum(np.prod(s) for _,s,_ in panels)
        for name,size,pos in panels:
            ET.SubElement(body,'geom',name='shell_'+name,type='box',size=' '.join(map(str,np.array(size)/2)),pos=' '.join(map(str,pos)),mass=str(shell['mass_g']/1000*np.prod(size)/volume),rgba='1 .65 .05 .7',contype='1',conaffinity='3',group='0',friction='1 .005 .0001')
    # BAM supplies torque and friction; remove the XML position-servo dynamics.
    for joint in tree.iter('joint'):
        joint.set('damping','0'); joint.set('frictionloss','0')
        joint.set('solreffriction','-50000 -200');joint.set('solimpfriction','.99 .9999 .001 .5 2')
    for act in tree.find('actuator'):
        act.tag='motor'; act.attrib.pop('class',None)
        act.set('gear','1');act.set('ctrllimited','false');act.set('forcelimited','true')
        act.set('forcerange','-.963365 .963365')
    assets={p.name:p.read_bytes() for p in (source/'assets').glob('*.stl')}
    model=mujoco.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'),assets)
    return model

def _runs(mask):
    padded=np.r_[False,np.asarray(mask,dtype=bool),False]
    return list(zip(np.flatnonzero(np.diff(padded.astype(int))==1),np.flatnonzero(np.diff(padded.astype(int))==-1)))

def classify_walk(t,x,clearance,upright,height):
    t=np.asarray(t);clearance=np.asarray(clearance)
    if len(t)<2:
        return dict(passed=False,displacement_m=0.,mean_forward_speed_m_s=None,swing_counts=[0,0],support_alternations=0,fell=False,first_fall_s=None)
    events=[]; counts=[]
    for leg in range(2):
        single=(clearance[:,leg]>.003)&(clearance[:,1-leg]<.001)
        valid=[(a,b) for a,b in _runs(single) if b-a>=2]
        counts.append(len(valid));events.extend((a,leg) for a,b in valid)
    events.sort(); alternations=sum(a[1]!=b[1] for a,b in zip(events,events[1:]))
    bad=(np.asarray(upright)<math.cos(math.radians(60)))|(np.asarray(height)<.055)
    falls=[(a,b) for a,b in _runs(bad) if b-a>=10]
    displacement=float(x[-1]-x[0])
    return dict(passed=bool(not falls and displacement>.1 and min(counts)>=3 and alternations>=5),
                displacement_m=displacement,mean_forward_speed_m_s=displacement/float(t[-1]-t[0]),
                swing_counts=counts,support_alternations=alternations,
                fell=bool(falls),first_fall_s=float(t[falls[0][0]]) if falls else None)

class Simulation:
    def __init__(self,source,policy,shell,seed,initial_angular_velocity=None):
        self.model=build_model(source,shell);self.data=mujoco.MjData(self.model)
        options=ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
        self.session=ort.InferenceSession(Path(policy).read_bytes(),sess_options=options,providers=['CPUExecutionProvider'])
        self.meta=self.session.get_modelmeta().custom_metadata_map
        if [(i.name,i.shape) for i in self.session.get_inputs()]!=[('obs',[1,61])]: raise ValueError('Policy input contract changed')
        if [(i.name,i.shape) for i in self.session.get_outputs()]!=[('actions',[1,14])]: raise ValueError('Policy output contract changed')
        names=self.meta['joint_names'].split(',')
        if names!=[self.model.actuator(i).name for i in range(self.model.nu)]: raise ValueError('Joint order mismatch')
        if not np.allclose(np.fromstring(self.meta['default_joint_pos'],sep=','),HOME,atol=.00051): raise ValueError('Home contract mismatch')
        if float(self.meta['action_scale'])!=1: raise ValueError('Unexpected action scale')
        bam_model=load_model(motor_name='xl330',model='m6');bam_model.actuator.kp=200.;bam_model.actuator.vin=7.4
        self.bam=MujocoController(bam_model,names,self.model,self.data,vin_drop_gain=.1,vin_min=6.)
        limit=7.4*bam_model.kt.value/bam_model.R.value
        self.model.actuator_forcerange[:]=[-limit,limit]
        self.qidx=self.model.jnt_qposadr[self.model.actuator_trnid[:,0]]
        self.vidx=self.model.jnt_dofadr[self.model.actuator_trnid[:,0]]
        self.root=self.model.body('trunk_base').id;self.floor=self.model.geom('floor').id
        self.feet=[self.model.geom(n).id for n in ['left_foot_collision','right_foot_collision']]
        self.shell_geoms={i for i in range(self.model.ngeom) if (self.model.geom(i).name or '').startswith('shell_')}
        self.data.qpos[:7]=[0,0,.125,1,0,0,0];self.data.qpos[self.qidx]=HOME
        # Paired deterministic initial angular-velocity perturbations, not random noise per run.
        perturbations=[(0.,0.,0.),(.03,-.02,0.),(-.03,.02,0.)]
        self.perturbation=perturbations[seed%3] if initial_angular_velocity is None else initial_angular_velocity
        self.data.qvel[3:6]=self.perturbation
        mujoco.mj_forward(self.model,self.data)
        self.bam.reset(self.data.qpos);self.bam.q_target=HOME.copy();self.previous=np.zeros(14)
        self.initial_shell_interference=self.geometry_interference()

    def geometry_interference(self):
        # Explicit distances include welded/parent bodies skipped by MuJoCo contact filtering.
        pairs=[]
        collision_geoms=[i for i in range(self.model.ngeom) if i not in self.shell_geoms and i!=self.floor and (self.model.geom_contype[i] or self.model.geom_conaffinity[i])]
        for a in self.shell_geoms:
            for b in collision_geoms:
                distance=mujoco.mj_geomDistance(self.model,self.data,a,b,.001,None)
                if distance<-.0005:
                    pairs.append(dict(geom1=self.model.geom(a).name,geom2=self.model.geom(b).name or ('geom_'+str(b)),penetration_mm=float(-distance*1000)))
        return pairs

    def interference(self):
        pairs=[]
        for contact in self.data.contact:
            a,b=int(contact.geom1),int(contact.geom2)
            if (a in self.shell_geoms or b in self.shell_geoms) and contact.dist<-.0005:
                pairs.append(dict(geom1=self.model.geom(a).name,geom2=self.model.geom(b).name,penetration_mm=float(-contact.dist*1000)))
        return pairs

    def observations(self,command):
        rotation=self.data.xmat[self.root].reshape(3,3)
        adr=self.model.sensor_adr[self.model.sensor('imu_ang_vel').id]
        return np.concatenate([self.data.sensordata[adr:adr+3],rotation.T@np.array([0.,0.,-1.]),self.data.qpos[self.qidx]-HOME,self.data.qvel[self.vidx],self.previous,command,np.zeros(10)]).astype(np.float32)

    def step(self,command):
        obs=self.observations(command)
        action=self.session.run(['actions'],{'obs':obs[None]})[0][0]
        if not np.isfinite(action).all(): raise RuntimeError('Nonfinite ONNX output')
        self.previous=action.copy();self.bam.q_target=HOME+action
        max_pen=0.;pen_pairs=[];torques=[]
        for _ in range(4):
            self.bam.update();mujoco.mj_step(self.model,self.data)
            pairs=self.interference()
            if pairs:
                pen_pairs=pairs;max_pen=max(max_pen,max(p['penetration_mm'] for p in pairs))
            torques.append(self.data.actuator_force.copy())
        geometric_pairs=self.geometry_interference()
        if geometric_pairs:
            pen_pairs=geometric_pairs;max_pen=max(max_pen,max(p['penetration_mm'] for p in geometric_pairs))
        return obs,action,np.max(np.abs(torques),axis=0),max_pen,pen_pairs

    def sample(self):
        rot=self.data.xmat[self.root].reshape(3,3)
        clearance=[mujoco.mj_geomDistance(self.model,self.data,self.floor,f,.5,None) for f in self.feet]
        contact=[False,False]
        for c in self.data.contact:
            for j,f in enumerate(self.feet):
                if {int(c.geom1),int(c.geom2)}=={self.floor,f} and c.dist<=.001: contact[j]=True
        return dict(t=self.data.time,qpos=self.data.qpos.copy(),qvel=self.data.qvel.copy(),clearance=clearance,contact=contact,
                    foot_xy=self.data.geom_xpos[self.feet,:2].copy(),upright=rot[2,2],height=self.data.xpos[self.root,2],
                    roll=math.atan2(rot[2,1],rot[2,2]),pitch=math.asin(np.clip(-rot[2,0],-1,1)),yaw=math.atan2(rot[1,0],rot[0,0]))

def run_trial(args,seed,shell,*,command_profile=None,initial_angular_velocity=None):
    sim=Simulation(args.source,args.policy,shell,seed,initial_angular_velocity)
    initial=sim.sample();initial.update(obs=sim.observations([0,0,0]),action=np.zeros(14),tau=np.zeros(14),shell_pen_mm=max((p['penetration_mm'] for p in sim.initial_shell_interference),default=0.),command=[0.,0.,0.])
    rows=[initial];worst_pairs=sim.initial_shell_interference;failure=None
    for i in range(round((args.duration+4)/CONTROL_DT)):
        walking=2<=sim.data.time<2+args.duration
        yaw_error=math.remainder(initial['yaw']-rows[-1]['yaw'],2*math.pi)
        yaw_rate=float(np.clip(args.heading_gain*yaw_error,-args.heading_limit,args.heading_limit)) if walking else 0.
        forward_speed = args.speed if walking else 0.
        if walking and command_profile is not None:
            forward_speed,yaw_rate = command_profile(sim.data.time-2,forward_speed,yaw_rate)
        command=[forward_speed,0.,yaw_rate]
        try:
            obs,action,tau,pen,pairs=sim.step(command)
        except Exception as exc:
            failure=str(exc);break
        row=sim.sample();row.update(obs=obs,action=action,tau=tau,shell_pen_mm=pen,command=command)
        rows.append(row)
        if pairs and (not worst_pairs or max(p['penetration_mm'] for p in pairs)>max(p['penetration_mm'] for p in worst_pairs)):worst_pairs=pairs
        if not np.isfinite(sim.data.qpos).all() or sim.data.warning.number.sum():
            failure='Nonfinite state or MuJoCo warning';break
    arrays={key:np.asarray([r[key] for r in rows]) for key in rows[0]}
    walk=(arrays['t']>=2)&(arrays['t']<2+args.duration)
    result=classify_walk(arrays['t'][walk],arrays['qpos'][walk,0],arrays['clearance'][walk],arrays['upright'][walk],arrays['height'][walk])
    # Any fall during settling/stopping also invalidates the full run.
    full=classify_walk(arrays['t'],arrays['qpos'][:,0],arrays['clearance'],arrays['upright'],arrays['height'])
    result['passed']=bool(result['passed'] and not full['fell'] and not failure and arrays['t'][-1]>=args.duration+3.99)
    result['fell']=full['fell'];result['first_fall_s']=full['first_fall_s']
    measured=walk if walk.any() else np.ones(len(arrays['t']),dtype=bool)
    slipping=[];slip_paths=[]
    for leg in range(2):
        for a,b in _runs(arrays['contact'][walk,leg]):
            xy=arrays['foot_xy'][walk,leg][a:b]
            if len(xy)>1:
                slipping.append(float(np.linalg.norm(xy[-1]-xy[0])))
                slip_paths.append(float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()))
    result['walking_passed']=result['passed']
    result['fit_passed']=bool(float(arrays['shell_pen_mm'].max())<=.5)
    result['slip_passed']=max(slip_paths,default=0.)<=.015
    result['passed']=bool(result['walking_passed'] and result['fit_passed'] and result['slip_passed'])
    final_yaw_deg=float(np.degrees(math.remainder(arrays['yaw'][measured][-1]-initial['yaw'],2*math.pi)))
    if args.heading_gain:
        result['heading_passed']=abs(final_yaw_deg)<=10.
        result['passed']=bool(result['passed'] and result['heading_passed'])
    result.update(seed=seed,initial_angular_velocity_rad_s=sim.perturbation,mass_g=float(sim.model.body_mass.sum()*1000),shell=shell,
                  heading_gain=args.heading_gain,heading_limit_rad_s=args.heading_limit,final_walk_heading_error_deg=final_yaw_deg,
                  policy_sha256=sha(args.policy),policy_metadata=sim.meta,physics_dt_s=DT,control_dt_s=CONTROL_DT,
                  duration_s=float(arrays['t'][-1]),command_speed_m_s=args.speed,error=failure,
                  initial_shell_interference=sim.initial_shell_interference,worst_shell_interference=worst_pairs,
                  max_shell_penetration_mm=float(arrays['shell_pen_mm'].max()),
                  tilt_rms_deg=float(np.degrees(np.sqrt(np.mean(np.arccos(np.clip(arrays['upright'][measured],-1,1))**2)))),
                  roll_std_deg=float(np.degrees(np.std(arrays['roll'][measured]))),pitch_std_deg=float(np.degrees(np.std(arrays['pitch'][measured]))),
                  peak_torque_nm=float(arrays['tau'].max()),max_stance_slip_m=max(slipping,default=0.),
                  lateral_displacement_m=float(arrays['qpos'][measured][-1,1]-arrays['qpos'][measured][0,1]),
                  max_stance_slip_path_m=max(slip_paths,default=0.),
                  acceptance_thresholds=dict(single_support_lift_m=.003,opposite_clearance_max_m=.001,single_support_min_s=.04,min_swings_per_leg=3,min_alternations=5,min_forward_displacement_m=.1,max_stance_slip_path_m=.015,max_shell_penetration_mm=.5,fall_tilt_deg=60,fall_height_m=.055,fall_persistence_s=.2),
                  runner_sha256=sha(__file__),
                  speed_tracking_error_m_s=None if result['mean_forward_speed_m_s'] is None else result['mean_forward_speed_m_s']-args.speed,
                  warning_counts=sim.data.warning.number.tolist(),versions=dict(mujoco=mujoco.__version__,onnxruntime=ort.__version__,numpy=np.__version__))
    output=ROOT/'results'/args.label;output.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(output/f'trial_{seed}.npz',**arrays)
    (output/f'trial_{seed}.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(json.dumps({k:result[k] for k in ['seed','passed','fell','mean_forward_speed_m_s','swing_counts','support_alternations','max_shell_penetration_mm','tilt_rms_deg','error']}),flush=True)
    return result

def input_record(path):
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return path.name


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,default=DEFAULT_SOURCE);parser.add_argument('--policy',type=Path,default=DEFAULT_POLICY)
    parser.add_argument('--case',choices=['baseline','shell'],default='baseline');parser.add_argument('--label',default='baseline')
    parser.add_argument('--duration',type=float,default=20.);parser.add_argument('--speed',type=float,default=.15)
    parser.add_argument('--seeds',type=int,nargs='+',default=[0,1,2]);parser.add_argument('--shell-config',type=Path)
    parser.add_argument('--heading-gain',type=float,default=0.);parser.add_argument('--heading-limit',type=float,default=.6)
    args=parser.parse_args()
    if args.duration<1 or args.speed<=0:parser.error('duration >=1 and positive forward speed required')
    if not math.isfinite(args.heading_gain) or not math.isfinite(args.heading_limit) or args.heading_gain<0 or args.heading_limit<=0:parser.error('heading gain must be finite and nonnegative; limit must be finite and positive')
    if not args.label or not all(char.isascii() and (char.isalnum() or char in '_-') for char in args.label):
        parser.error('label must use ASCII letters, digits, underscores or hyphens')
    if (ROOT / 'results' / args.label).exists():
        parser.error(f'Result directory already exists: {args.label}')
    shell=None if args.case=='baseline' else (json.loads(args.shell_config.read_text()) if args.shell_config else SHELL_INITIAL)
    results=[run_trial(args,seed,shell) for seed in args.seeds]
    manifest=dict(source=input_record(args.source),policy=input_record(args.policy),model_sha256=sha(args.source/'robot_allcollisions.xml'),
                  policy_sha256=sha(args.policy),bam_revision='62bd8ce12154340be97e06f7f41a0ca8f116d967',actuator='BAM CPU XL330 M6, kp=200, vin=7.4, voltage drop gain=.1, vin_min=6; no added action delay',
                  passed=sum(r['passed'] for r in results),trials=len(results),results=results)
    (ROOT/'results'/args.label/'summary.json').write_text(json.dumps(manifest,indent=2),encoding='utf8')

if __name__=='__main__':main()
