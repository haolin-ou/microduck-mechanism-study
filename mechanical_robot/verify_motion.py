"""Measured free-body motion acceptance tests; no pose animation or external forces.

Run against an explicit scene. Failure is evidence, never converted to success.
All angles use continuous SO(3) increments rather than wrapped Euler pitch.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from runtime import ReferenceSimulation, DEFAULT_SCENE, DESIGN


def rotation_increment(previous, current, axis):
    """Signed incremental rotation projected on a fixed world lateral axis."""
    delta = np.ascontiguousarray(current @ previous.T)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, delta.ravel())
    if quat[0] < 0: quat = -quat
    length = np.linalg.norm(quat[1:])
    if length < 1e-12: return 0.
    angle = 2*math.atan2(float(length), float(quat[0]))
    return float(angle*np.dot(quat[1:]/length, axis))


def contacts(sim):
    """Only force-bearing contacts with world/ground count, never self-contact."""
    result = {'left_foot':False, 'right_foot':False, 'head':False, 'body':False,
              'any':False, 'normal_force_N':0.}
    head_names = {'neck','neck_pitch','yaw_roll_motion','jaw_soft','head_loop'}
    head_ids = set()
    for bid in range(sim.model.nbody):
        parent = bid
        while parent > 0:
            if sim.model.body(parent).name in head_names:
                head_ids.add(bid); break
            parent = int(sim.model.body_parentid[parent])
    force = np.zeros(6)
    for i, contact in enumerate(sim.data.contact):
        g1,g2 = int(contact.geom1),int(contact.geom2)
        b1,b2 = int(sim.model.geom_bodyid[g1]),int(sim.model.geom_bodyid[g2])
        if (b1 == 0) == (b2 == 0): continue
        mujoco.mj_contactForce(sim.model,sim.data,i,force)
        if force[0] <= .05: continue
        geom = g2 if b1 == 0 else g1
        body = int(sim.model.geom_bodyid[geom])
        name = sim.model.geom(geom).name or ''
        bname = sim.model.body(body).name or ''
        result['any'] = True
        result['normal_force_N'] += float(force[0])
        if 'left_foot' in name or bname == 'ankle_left': result['left_foot']=True
        elif 'right_foot' in name or bname == 'ankle_right': result['right_foot']=True
        elif body in head_ids: result['head']=True
        elif body == sim.trunk_id: result['body']=True
    return result


class Trace:
    def __init__(self, sim):
        self.sim=sim
        self.previous=sim.data.xmat[sim.trunk_id].reshape(3,3).copy()
        yaw=sim.yaw()
        self.axis=np.array([-math.sin(yaw),math.cos(yaw),0.])
        self.total=0.
        self.body_pitch=0.
        self.yaw_change=0.
        self.last_yaw=yaw
        self.body_forward=0.
        self.body_lateral=0.
        self.path_length=0.
        self.previous_position=sim.data.qpos[sim.root_adr:sim.root_adr+3].copy()
        self.samples=[]
        self.origin=sim.data.qpos[sim.root_adr:sim.root_adr+3].copy()
        self.start_time=float(sim.data.time)

    def sample(self):
        sim=self.sim
        rotation=sim.data.xmat[sim.trunk_id].reshape(3,3).copy()
        self.total += rotation_increment(self.previous,rotation,self.axis)
        self.body_pitch += rotation_increment(self.previous,rotation,self.previous[:,1])
        position=sim.data.qpos[sim.root_adr:sim.root_adr+3]
        displacement=position[:2]-self.previous_position[:2]
        self.body_forward += float(displacement @ np.array([math.cos(self.last_yaw),math.sin(self.last_yaw)]))
        self.body_lateral += float(displacement @ np.array([-math.sin(self.last_yaw),math.cos(self.last_yaw)]))
        self.path_length += float(np.linalg.norm(displacement))
        yaw=sim.yaw()
        self.yaw_change += math.atan2(math.sin(yaw-self.last_yaw),math.cos(yaw-self.last_yaw))
        self.last_yaw=yaw
        self.previous_position=position.copy()
        self.previous=rotation
        touch=contacts(sim)
        self.samples.append(dict(time_s=float(sim.data.time-self.start_time),
            position_m=sim.data.qpos[sim.root_adr:sim.root_adr+3].tolist(),
            uprightness=sim.uprightness(), forward_rotation_rad=self.total, body_pitch_integral_rad=self.body_pitch, yaw_change_rad=self.yaw_change,
            speed_m_s=float(np.linalg.norm(sim.data.qvel[sim.root_dof_adr:sim.root_dof_adr+2])),
            contacts=touch, max_motor_torque_Nm=float(np.abs(sim.data.actuator_force).max())))

    def run(self,duration,command=(0,0,0)):
        for _ in range(round(duration/self.sim.control_dt)):
            self.sim.step(command);self.sample()

    def metrics(self):
        s=self.samples
        if not s: return {}
        p=np.array([x['position_m'] for x in s])
        tail=s[-round(2/self.sim.control_dt):]
        return dict(duration_s=s[-1]['time_s'], displacement_m=(p[-1]-self.origin).tolist(),
            minimum_uprightness=min(x['uprightness'] for x in s),
            trunk_height_range_m=[float(p[:,2].min()),float(p[:,2].max())],
            net_forward_rotation_rad=self.total,
            body_pitch_integral_rad=self.body_pitch, yaw_change_rad=self.yaw_change,
            body_forward_travel_m=self.body_forward, body_lateral_travel_m=self.body_lateral,
            path_length_m=self.path_length,
            maximum_forward_rotation_rad=max(x['forward_rotation_rad'] for x in s),
            ground_contact_fraction=sum(x['contacts']['any'] for x in s)/len(s),
            head_ground_contact_s=sum(x['contacts']['head'] for x in s)*self.sim.control_dt,
            body_ground_contact_s=sum(x['contacts']['body'] for x in s)*self.sim.control_dt,
            single_support_s=[sum(x['contacts'][foot] and not x['contacts'][other] for x in s)*self.sim.control_dt for foot,other in [('left_foot','right_foot'),('right_foot','left_foot')]],
            final_2s_minimum_uprightness=min(x['uprightness'] for x in tail),
            final_2s_minimum_height_m=min(x['position_m'][2] for x in tail),
            final_2s_foot_support_fraction=sum(x['contacts']['left_foot'] or x['contacts']['right_foot'] for x in tail)/len(tail),
            final_2s_drift_m=float(np.linalg.norm(p[-1,:2]-np.array(tail[0]['position_m'][:2]))),
            final_speed_m_s=s[-1]['speed_m_s'],
            max_motor_torque_Nm=max(x['max_motor_torque_Nm'] for x in s),
            physics_warnings=int(self.sim.data.warning.number.sum()),
            finite_state=bool(np.isfinite(self.sim.data.qpos).all() and np.isfinite(self.sim.data.qvel).all()))


def settled(sim,seconds=2.):
    sim.reset()
    for _ in range(round(seconds/sim.control_dt)): sim.step()


def active_maneuver_metrics(samples, duration, control_dt):
    active = [sample for sample in samples if sample['time_s'] <= duration+1e-9]
    if not active: raise ValueError('No samples in the active maneuver interval')
    return dict(duration_s=duration, samples=len(active),
                ground_contact_fraction=sum(s['contacts']['any'] for s in active)/len(active),
                head_ground_contact_s=sum(s['contacts']['head'] for s in active)*control_dt,
                body_ground_contact_s=sum(s['contacts']['body'] for s in active)*control_dt)


def roll_case(sim,duration):
    sim.policy.behavior_durations['roulade']=float(duration)
    settled(sim)
    trace=Trace(sim)
    sim.trigger_roll()
    trace.run(duration+3.)
    m=trace.metrics()
    active=active_maneuver_metrics(trace.samples,duration,sim.control_dt)
    m['active_maneuver']=active
    checks=dict(full_forward_turn=5.5 <= m['net_forward_rotation_rad'] <= 7.2 and 5.5 <= m['body_pitch_integral_rad'] <= 7.2,
        head_or_body_on_ground=active['head_ground_contact_s']+active['body_ground_contact_s']>=.04,
        supported_roll=active['ground_contact_fraction']>=.7,
        forward_travel=m['displacement_m'][0]>.04,
        standing_after_roll=m['final_2s_minimum_uprightness']>.85 and m['final_2s_minimum_height_m']>.08,
        stable_feet=m['final_2s_foot_support_fraction']>.9 and m['final_2s_drift_m']<.12 and m['final_speed_m_s']<.1,
        sound_physics=m['physics_warnings']==0 and m['finite_state'])
    m.update(behavior_duration_s=duration, passed=all(checks.values()),checks=checks)
    return m,trace.samples


def start_stop_passed(metrics):
    return bool(metrics['minimum_uprightness']>.8
                and max(metrics['stop_speeds_m_s'])<.1
                and min(metrics['cycle_forward_travel_m'])>.015
                and min(metrics['single_support_s'])>.05)


def scene_hashes(scene):
    pending=[Path(scene).resolve()]; result={}
    while pending:
        path=pending.pop()
        if str(path) in result: continue
        result[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
        pending.extend(path.parent / node.attrib['file'] for node in ET.parse(path).getroot().iter('include'))
    return result


def verify(scene,output,quick=False,roll_duration=None,heading_hold=False,fold_fraction=None):
    started=time.perf_counter()
    sim=ReferenceSimulation(scene=scene,heading_hold=heading_hold,fold_fraction=fold_fraction)
    report={'scene':str(Path(scene).resolve()), 'scene_sha256':hashlib.sha256(Path(scene).read_bytes()).hexdigest(),
            'source_xml_hashes':scene_hashes(scene), 'mujoco_version':mujoco.__version__,'control_hz':50,'physics_hz':200,
            'hardware':{'actuated_dofs':14,'servo_cad_instances':15,'mass_estimate_kg':float(sim.model.body_mass.sum()),'voltage_note':'7.4V is the upstream BAM simulation setting, not a validated XL330 hardware supply rating','motor':'XL330 BAM M6','voltage_V':7.4,'kp_firmware':200,'voltage_sag_gain':.1,
                        'force_limit_Nm':float(sim.model.actuator_forcerange[:,1].max()),'free_root':True,'external_forces':False},
            'policy_files':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [sim.policy_path,sim.roll_policy_path]},
            'geometry_sha256':hashlib.sha256(b''.join(np.ascontiguousarray(a).tobytes() for a in [sim.model.body_pos,sim.model.body_quat,sim.model.body_mass,sim.model.body_inertia,sim.model.geom_pos,sim.model.geom_quat,sim.model.geom_size,sim.model.mesh_vert,sim.model.mesh_face])).hexdigest(),'motion_config_sha256':hashlib.sha256(Path(__file__).with_name('motion_config.json').read_bytes()).hexdigest(),'quick':quick,'heading_hold':heading_hold,'fold_target_method':'independent IK crouch with ankle balance feedback','heading_gain':sim.heading_gain if heading_hold else None,'scenarios':{},'perturbations':{'run':False,'reason':'Nominal tests must all pass first'}}
    traces={}
    settled(sim)
    trace=Trace(sim);trace.run(2. if quick else 10.)
    m=trace.metrics();m['passed']=bool(m['minimum_uprightness']>.85 and m['trunk_height_range_m'][0]>.08 and m['final_2s_foot_support_fraction']>.9 and np.linalg.norm(m['displacement_m'][:2])<.1)
    report['scenarios']['standing']=m;traces['standing']=trace.samples
    settled(sim)
    trace=Trace(sim);duration=3. if quick else 30.;trace.run(duration,(.4,0,0))
    m=trace.metrics();m['command_m_s']=[.4,0,0]
    m['passed']=bool(m['minimum_uprightness']>.8 and m['trunk_height_range_m'][0]>.065 and m['displacement_m'][0]>.02*duration and min(m['single_support_s'])>.05)
    report['scenarios']['walking']=m;traces['walking']=trace.samples
    settled(sim)
    trace=Trace(sim);stop_speeds=[];cycle_travel=[]
    for _ in range(2 if quick else 10):
        origin=sim.data.qpos[sim.root_adr:sim.root_adr+2].copy()
        heading=np.array([math.cos(sim.yaw()),math.sin(sim.yaw())])
        trace.run(1.,(.4,0,0))
        cycle_travel.append(float(np.dot(sim.data.qpos[sim.root_adr:sim.root_adr+2]-origin,heading)))
        trace.run(1.);stop_speeds.append(float(np.linalg.norm(sim.data.qvel[sim.root_dof_adr:sim.root_dof_adr+2])))
    m=trace.metrics();m['stop_speeds_m_s']=stop_speeds;m['cycles']=len(stop_speeds);m['cycle_forward_travel_m']=cycle_travel
    m['passed']=start_stop_passed(m)
    report['scenarios']['start_stop']=m;traces['start_stop']=trace.samples
    for duration in ([roll_duration] if roll_duration is not None else [1.,2.]):
        m,samples=roll_case(sim,duration);name=f'roll_{duration:g}s'
        report['scenarios'][name]=m;traces[name]=samples
    rolls=[(n,m) for n,m in report['scenarios'].items() if n.startswith('roll_')]
    best_name,best=max(rolls,key=lambda item:(item[1]['passed'],sum(item[1]['checks'].values()),item[1]['maximum_forward_rotation_rad']))
    report['selected_roll_duration_s']=best['behavior_duration_s']
    report['selected_roll_case']=best_name
    settled(sim)
    trace=Trace(sim);sim.toggle_fold();trace.run(5.)
    fold_error=float(np.sqrt(np.mean((sim.data.qpos[sim.policy.joint_qpos_indices]-sim.fold_targets)**2)))
    m=trace.metrics();m['joint_target_rmse_rad']=fold_error;m['clearance_scope']='Target tracking and dynamic stability measured here; original hardware mesh clearance is checked in the separate assembly review';m['scenario_name']='independent_fold_target';m['target_description']=sim.motion_config['description'];m['fold_targets_by_name']=sim.motion_config['fold_targets_by_name'];m['ankle_balance']=sim.motion_config['ankle_balance']
    m['passed']=bool(fold_error<.2 and m['minimum_uprightness']>.85 and m['head_ground_contact_s']+m['body_ground_contact_s']==0 and m['final_2s_minimum_uprightness']>.85 and m['final_2s_foot_support_fraction']>.9 and m['final_speed_m_s']<.1 and m['finite_state'] and m['physics_warnings']==0)
    report['scenarios']['fold']=m;traces['fold']=trace.samples
    sim.toggle_fold();trace=Trace(sim);trace.run(5.)
    m=trace.metrics();m['stand_target_rmse_rad']=float(np.sqrt(np.mean((sim.data.qpos[sim.policy.joint_qpos_indices]-sim.policy.default_pose)**2)));m['passed']=bool(m['final_2s_minimum_uprightness']>.85 and m['final_2s_minimum_height_m']>.08 and m['final_2s_foot_support_fraction']>.9 and m['stand_target_rmse_rad']<.2 and m['final_speed_m_s']<.1)
    report['scenarios']['unfold']=m;traces['unfold']=trace.samples
    required=['standing','walking','start_stop',best_name,'fold','unfold']
    nominal_passed=all(report['scenarios'][name]['passed'] for name in required)
    report['nominal_passed']=nominal_passed
    # Perturb model parameters only; never inject a force or change moving qpos.
    if nominal_passed and not quick:
        rng=np.random.default_rng(20261012);results=[]
        base_friction=sim.model.geom_friction.copy();base_mass=sim.model.body_mass.copy();base_inertia=sim.model.body_inertia.copy()
        for index in range(20):
            friction=float(rng.uniform(.9,1.1));mass=float(rng.uniform(.95,1.05))
            sim.model.geom_friction[:]=base_friction*friction
            sim.model.body_mass[:]=base_mass*mass;sim.model.body_inertia[:]=base_inertia*mass
            mujoco.mj_setConst(sim.model,sim.data)
            m,_=roll_case(sim,best['behavior_duration_s'])
            results.append(dict(index=index,friction_scale=friction,mass_inertia_scale=mass,**m))
        report['perturbations']={'run':True,'seed':20261012,'count':20,'passed_count':sum(r['passed'] for r in results),'results':results,
            'scope':'roll, floor friction +/-10%, rigid body mass/inertia +/-5%; no external forces'}
    report['passed']=bool(nominal_passed and not quick and report['perturbations'].get('passed_count')==20)
    report['wall_time_s']=time.perf_counter()-started
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    output.with_name(output.stem+'_traces.json').write_text(json.dumps(traces,separators=(',',':'))+'\n',encoding='utf-8')
    print(json.dumps(report,indent=2))
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path,default=DEFAULT_SCENE)
    parser.add_argument('--output',type=Path,default=DESIGN/'artifacts/motion_verification.json')
    parser.add_argument('--quick',action='store_true')
    parser.add_argument('--roll-duration',type=float)
    parser.add_argument('--fold-fraction',type=float,help='STAND-to-FOLD fraction; defaults to 0.78 for reference geometry, 1.0 for original')
    parser.add_argument('--heading-hold',action='store_true',help='Use only policy yaw commands to hold the heading at each straight-walk start')
    args=parser.parse_args()
    report=verify(args.scene,args.output,args.quick,args.roll_duration,args.heading_hold,args.fold_fraction)
    return 0 if report['passed'] else 1

if __name__=='__main__': sys.exit(main())
