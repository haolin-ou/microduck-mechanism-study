"""Physical payload with a releasable ideal grip and policy head commands."""
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from grasp_config import validate

HEAD=('neck_pitch','head_pitch','head_yaw','head_roll')
OBJECT='editor_grasp_object'

def add_grasp(robot,scene,settings):
    cfg=validate(settings)
    if not cfg['enabled']:return
    world=robot.find('worldbody')
    half=cfg['size_mm']/2000
    body=ET.SubElement(world,'body',name=OBJECT,pos='0.15 0 0.2')
    ET.SubElement(body,'freejoint',name='editor_grasp_free')
    ET.SubElement(body,'geom',name='editor_grasp_geom',type='box',size=' '.join([str(half)]*3),
                  mass=str(cfg['mass_g']/1000),rgba='.15 .68 .88 1',group='2',contype='8',conaffinity='5',friction='.8 .005 .0001')
    support=ET.SubElement(world,'body',name='editor_grasp_support_body',mocap='true',pos='.15 0 -.81')
    # Fixed compiled bounds; move the kinematic post instead of resizing it.
    # Its bottom stays below the opaque floor for every allowed robot height.
    width=max(half+.003,.012)
    ET.SubElement(support,'geom',name='editor_grasp_support',type='box',size=f'{width} {width} 1',
                  density='0',rgba='.48 .55 .63 1',group='2',contype='4',conaffinity='8')
    equality=robot.find('equality')
    if equality is None:equality=ET.SubElement(robot,'equality')
    ET.SubElement(equality,'weld',name='editor_grasp_weld',body1='jaw_soft',body2=OBJECT,
                  active='false',solref='.03 1',torquescale='.03')
    contact=robot.find('contact')
    if contact is None:contact=ET.SubElement(robot,'contact')
    ET.SubElement(contact,'exclude',body1='jaw_soft',body2=OBJECT)
    # Free body comes after all original coordinates; preserve existing keyframes.
    for key in robot.findall('keyframe/key')+scene.findall('keyframe/key'):
        if 'qpos' in key.attrib:key.set('qpos',key.get('qpos')+' .15 0 .2 1 0 0 0')
        if 'qvel' in key.attrib:key.set('qvel',key.get('qvel')+' 0 0 0 0 0 0')

class GraspController:
    def __init__(self,sim,settings):
        self.sim=sim;self.model=sim.model;self.data=sim.data
        self.settings=validate(settings);self.enabled=self.settings['enabled']
        self.object_id=None
        self.mode='idle';self.status='未启用夹持实验'
        self.command=np.zeros(4);self.goal=np.zeros(4);self.elapsed=0.
        self.reference=None
        if not self.enabled:return
        self.object_id=self.model.body(OBJECT).id
        self.jaw_id=self.model.body('jaw_soft').id
        self.site_id=self.model.site('mouth_tip').id
        self.weld_id=self.model.equality('editor_grasp_weld').id
        joint=self.model.joint('editor_grasp_free')
        self.free_adr=int(joint.qposadr[0]);self.free_dof=int(joint.dofadr[0])
        self.head_adr=np.array([int(self.model.joint(n).qposadr[0]) for n in HEAD])
        self.head_dof=np.array([int(self.model.joint(n).dofadr[0]) for n in HEAD])
        self.head_act=np.array([self.model.actuator(n).id for n in HEAD])
        self.base=np.array([sim.policy.default_pose[i] for i in self.head_act])
        self._set_targets=sim.policy.set_position_targets
        sim.policy.set_position_targets=self.position_targets
        ranges=np.array([self.model.joint(n).range for n in HEAD])
        caps=np.array([1.1,1.1,1.4,.31])
        self.low=np.maximum(ranges[:,0]-self.base,-caps)
        self.high=np.minimum(ranges[:,1]-self.base,caps)
        self.scratch=mujoco.MjData(self.model)
        self.jac=np.zeros((3,self.model.nv))
        self.position_jac=np.zeros((3,self.model.nv))
        self.reset()

    def position_targets(self,targets):
        # Keep the policy's leg targets; neck commands still pass through BAM.
        if self.mode!='idle':
            targets=np.asarray(targets).copy()
            targets[self.head_act]=self.base+self.command
        self._set_targets(targets)

    @property
    def held(self):
        return bool(self.enabled and self.data.eq_active[self.weld_id])

    def require_enabled(self):
        if not self.enabled:raise ValueError('请先启用嘴部夹持实验，再点击“应用并重置”。')

    def configure_motion(self,settings):
        checked=validate(settings)
        if any(checked[k]!=self.settings[k] for k in ('enabled','mass_g','size_mm')):
            raise ValueError('物体设置已修改，请先点击“应用并重置”。')
        self.settings=checked

    def target(self):
        return np.clip(np.deg2rad([self.settings[k] for k in ('neck_deg','head_deg','yaw_deg','roll_deg')]),self.low,self.high)

    def pose(self,offset):
        self.scratch.qpos[:]=self.data.qpos
        self.scratch.qpos[self.head_adr]=self.base+offset
        mujoco.mj_forward(self.model,self.scratch)
        return self.scratch.site_xpos[self.site_id].copy(),self.scratch.site_xmat[self.site_id].reshape(3,3).copy()

    def reset(self):
        if not self.enabled:return
        self.data.eq_active[self.weld_id]=False
        self.command=np.zeros(4);self.goal=np.zeros(4);self.elapsed=0.;self.reference=None
        down=np.array([np.deg2rad(self.settings['pick_neck_deg']),0.,0.,0.])
        point,rotation=self.pose(down)
        half=self.settings['size_mm']/2000
        position=point+rotation[:,0]*(half+.003)
        position[2]=max(position[2],half+.005)
        self.data.qpos[self.free_adr:self.free_adr+7]=[*position,1.,0.,0.,0.]
        self.data.qvel[self.free_dof:self.free_dof+6]=0
        support=self.model.body('editor_grasp_support_body').id
        top=position[2]-half-.0005
        self.data.mocap_pos[self.model.body_mocapid[support]]=[position[0],position[1],top-1.]
        self.sim.policy.head_offset[:]=0.;self.sim.policy._update_command()
        self.mode='idle';self.status='待夹取 · 物体已放在嘴前支座上'
        self._set_targets(self.sim.policy.default_pose)
        mujoco.mj_forward(self.model,self.data)

    def pickup(self):
        self.require_enabled()
        if self.held:raise ValueError('已经夹住物体，可以调整头颈或开始持物行走。')
        self.goal=np.clip([np.deg2rad(self.settings['pick_neck_deg']),0,0,0],self.low,self.high)
        self.mode='approach';self.elapsed=0.;self.status='低头接近物体…'

    def grip_point(self):
        rotation=self.data.site_xmat[self.site_id].reshape(3,3)
        return self.data.site_xpos[self.site_id]+rotation[:,0]*(self.settings['size_mm']/2000+.003)

    def grip(self):
        self.require_enabled()
        if self.held:return
        distance=np.linalg.norm(self.grip_point()-self.data.xpos[self.object_id])
        if distance>.022:raise ValueError(f'嘴部距离物体 {distance*1000:.0f} mm，请先低头接近（需在 22 mm 内）。')
        # Capture the actual relative pose: activation never teleports the payload.
        r1=self.data.xmat[self.jaw_id].reshape(3,3)
        r2=self.data.xmat[self.object_id].reshape(3,3)
        relative=r1.T@(self.data.xpos[self.object_id]-self.data.xpos[self.jaw_id])
        quat=np.zeros(4);mujoco.mju_mat2Quat(quat,(r1.T@r2).ravel())
        self.model.eq_data[self.weld_id,3:6]=relative
        self.model.eq_data[self.weld_id,6:10]=quat
        self.data.eq_active[self.weld_id]=True
        self.mode='hold';self.status='已夹住物体 · 可手动调整或持物行走'
        self.reference=self.data.site_xmat[self.site_id].reshape(3,3).copy()

    def release(self):
        self.require_enabled()
        self.data.eq_active[self.weld_id]=False
        self.mode='manual';self.reference=None;self.goal=self.command.copy()
        self.status='已松开 · 物体自由落下'

    def manual(self,home=False):
        self.require_enabled()
        self.goal=np.zeros(4) if home else self.target()
        self.mode='manual';self.elapsed=0.
        _,self.reference=self.pose(self.goal)
        self.status='正在调整头颈姿态…'

    def stabilized_goal(self):
        actual=self.data.site_xmat[self.site_id].reshape(3,3)
        error=.5*sum((np.cross(actual[:,i],self.reference[:,i]) for i in range(3)),start=np.zeros(3))
        mujoco.mj_jacSite(self.model,self.data,None,self.jac,self.site_id)
        # Hold neck reach; use the remaining three axes for orientation.
        j=self.jac[:,self.head_dof[1:]]
        delta=j.T@np.linalg.solve(j@j.T+.02*np.eye(3),error)
        # Integrate bounded corrections to overcome gravity and motor stiction.
        # Rebuilding targets from measured joints would retain a static offset.
        target=self.command.copy()
        target[1:]+=delta*(6.*self.sim.control_dt)
        target[0]=self.goal[0]
        return np.clip(target,self.low,self.high)

    def approach_goal(self):
        # Close the measured position error after the nominal lowering motion.
        # Long decorative beaks amplify motor bias, so open-loop angles alone
        # need not reach the staging object. Commands still go through BAM.
        point=self.grip_point()
        error=self.data.xpos[self.object_id]-point
        mujoco.mj_jac(self.model,self.data,self.position_jac,None,point,self.jaw_id)
        j=self.position_jac[:,self.head_dof]
        delta=j.T@np.linalg.solve(j@j.T+.0001*np.eye(3),error)
        return np.clip(self.command+delta*(3.*self.sim.control_dt),self.low,self.high)

    def before_step(self):
        if not self.enabled or self.mode=='idle':return
        dt=self.sim.control_dt;self.elapsed+=dt
        goal=self.goal
        if self.mode=='approach' and self.elapsed>=self.settings['move_seconds']:
            goal=self.approach_goal()
        if self.held and self.settings['stabilize'] and self.mode=='hold' and self.reference is not None:
            goal=self.stabilized_goal()
        rate=np.deg2rad(60.)/self.settings['move_seconds']
        if self.held and self.settings['stabilize'] and self.mode=='hold':rate=np.deg2rad(90.)
        self.command+=np.clip(goal-self.command,-rate*dt,rate*dt)
        self.command=np.clip(self.command,self.low,self.high)
        self.sim.policy.head_offset[:]=self.command
        self.sim.policy._update_command()

    def after_step(self):
        if not self.enabled:return
        duration=self.settings['move_seconds']
        if self.mode=='approach' and self.elapsed>=duration:
            if np.linalg.norm(self.grip_point()-self.data.xpos[self.object_id])<=.022:
                self.grip();self.mode='lift';self.elapsed=0.;self.goal=self.target();self.status='夹住物体 · 正在抬头…'
                _,self.reference=self.pose(self.goal)
            elif self.elapsed>duration+6:
                self.mode='missed';self.status='未够到物体 · 请复位，或调整低头角度后再试'
        elif self.mode in ('lift','manual') and self.elapsed>=duration:
            self.mode='hold' if self.held else 'manual'
            self.status='持物中 · 姿态补偿开启' if self.held and self.settings['stabilize'] else ('持物中' if self.held else '头颈姿态已设置')
