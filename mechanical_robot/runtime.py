"""Control adapter for the rebuilt mechanism; source policy is a migration trial."""
from pathlib import Path
import json
import math
import sys
import mujoco
import numpy as np

WORKSPACE=Path(__file__).resolve().parent.parent
if str(WORKSPACE) not in sys.path:sys.path.insert(0,str(WORKSPACE))
from reference_robot.runtime import ReferenceSimulation as OriginalRuntime
from reference_robot.runtime import ORIGINAL_SCENE,DEFAULT_POLICY,ROLL_POLICY
DESIGN=Path('D:/Microduck/designs/mechanical_robot')
DEFAULT_SCENE=DESIGN/'scene.xml'

class MechanicalSimulation(OriginalRuntime):
    def __init__(self,scene=DEFAULT_SCENE,roll_duration=3.0,heading_hold=True,fold_fraction=None,**kwargs):
        self.layout_path=Path(scene).parent/'mechanical_changes.json'
        self.layout=json.loads(self.layout_path.read_text(encoding='utf-8-sig'))
        config_path=Path(__file__).with_name('motion_config.json')
        self.motion_config=json.loads(config_path.read_text(encoding='utf-8-sig')) if config_path.exists() else {}
        self.initial_root_height=float(self.layout['initial_root_height_m'])
        if not .07<self.initial_root_height<.23:raise ValueError('Invalid rebuilt-mechanism root height')
        super().__init__(scene=scene,roll_duration=roll_duration,heading_hold=heading_hold,
                         fold_fraction=.5 if fold_fraction is None else fold_fraction,**kwargs)
        if 'fold_targets_by_name' in self.motion_config:
            self.fold_targets=np.array([self.motion_config['fold_targets_by_name'][name] for name in self.joint_names])
            if np.any(self.fold_targets<self.joint_limits[:,0]) or np.any(self.fold_targets>self.joint_limits[:,1]):
                raise ValueError('Configured folding pose exceeds a joint limit')
        self._set_motor_targets=self.policy.set_position_targets
        self.policy.set_position_targets=self._balanced_fold_targets
        self.reset()

    def _balanced_fold_targets(self,targets):
        targets=np.asarray(targets,dtype=float).copy()
        self.fold_balance_correction=0.
        if self.mode in ('folding','folded','unfolding'):
            gain=self.motion_config.get('ankle_balance',{})
            rotation=self.data.xmat[self.trunk_id].reshape(3,3)
            pitch=math.atan2(rotation[0,2],rotation[2,2])
            pitch_rate=float(self.data.qvel[self.root_dof_adr+4])
            correction=float(np.clip(float(gain.get('kp',2.5))*pitch+float(gain.get('kd',.16))*pitch_rate,-.3,.3))
            targets[self.joint_names.index('left_ankle')]+=correction
            targets[self.joint_names.index('right_ankle')]-=correction
            self.fold_balance_correction=correction
        self._set_motor_targets(np.clip(targets,self.joint_limits[:,0],self.joint_limits[:,1]))

    def reset(self):
        targets=self.motion_config.get('stand_targets_by_name',self.layout.get('default_motor_targets_by_name',{}))
        if targets:
            self.policy.default_pose[:]=[targets.get(name,float(value)) for name,value in zip(self.joint_names,self.policy.default_pose)]
        super().reset()
        self.data.qpos[self.root_adr+2]=self.initial_root_height
        self.bam.reset(self.data.qpos)
        self.bam.last_ts=self.data.time
        self.policy.set_position_targets(self.policy.default_pose)
        mujoco.mj_forward(self.model,self.data)

ReferenceSimulation=MechanicalSimulation
