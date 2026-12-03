"""Reference robot: original 14-servo ONNX policies and unchanged BAM motor physics.

Only reset() writes configurations. All motion, including folding, is generated
by bounded servo targets and free-root MuJoCo integration. Passive joints may be
interspersed because the upstream policy uses actuator transmission indices.
"""
from __future__ import annotations
from contextlib import nullcontext, redirect_stdout
import io
import math
from pathlib import Path
import sys
import mujoco
import numpy as np

PROJECT = Path('D:/Microduck')
DESIGN = PROJECT / 'designs/reference_robot'
DEFAULT_SCENE = DESIGN / 'scene.xml'
ORIGINAL_SCENE = PROJECT / 'vendor/microduck_rl/src/mjlab_microduck/robot/microduck/scene.xml'
DEFAULT_POLICY = PROJECT / 'policies/velstand.onnx'
ROLL_POLICY = DESIGN / 'policies/roulade.onnx'
if str(PROJECT) not in sys.path:
    sys.path.insert(0, str(PROJECT))
from duck_sim import load_official_controller

# The source scene's FOLD motor targets, indexed by name, clipped to actual limits.
FOLD = dict(left_hip_yaw=0, left_hip_roll=0, left_hip_pitch=1.57,
            left_knee=1.57, left_ankle=0, neck_pitch=1, head_pitch=1,
            head_yaw=0, head_roll=0, right_hip_yaw=0, right_hip_roll=0,
            right_hip_pitch=-1.57, right_knee=-1.57, right_ankle=0)

class ReferenceSimulation:
    control_dt = .02
    substeps = 4
    fold_transition_s = 2.0

    def __init__(self, scene=DEFAULT_SCENE, roll_duration=2.0,
                 policy_path=DEFAULT_POLICY, roll_policy_path=ROLL_POLICY,
                 standing_policy_path=None, verbose=False, heading_hold=False, heading_gain=2.0, fold_fraction=None):
        if not math.isfinite(roll_duration) or roll_duration < self.control_dt:
            raise ValueError('roll_duration must be finite and at least one control step')
        if not math.isfinite(heading_gain) or not 0 < heading_gain <= 10:
            raise ValueError('heading_gain must be finite in (0, 10]')
        self.heading_hold = bool(heading_hold)
        self.heading_gain = float(heading_gain)
        if fold_fraction is not None and (not math.isfinite(fold_fraction) or not 0 < fold_fraction <= 1):
            raise ValueError('fold_fraction must be finite in (0, 1]')
        self.verbose = verbose
        self.scene = Path(scene)
        self.policy_path = Path(policy_path)
        self.roll_policy_path = Path(roll_policy_path)
        for p in (self.scene, self.policy_path, self.roll_policy_path):
            if not p.is_file(): raise FileNotFoundError(p)
        official = load_official_controller()
        with self._quiet():
            motor = official.load_bam_model(official.BAM_KP_FW, 7.4, None)
            self.model, self.data, self.bam, self.actuator_names = official.load_mujoco_with_bam(
                str(self.scene), motor, .005, .1, official.BAM_VIN_MIN)
            self.policy = official.PolicyInference(
                self.model, self.data, walking_onnx_path=str(self.policy_path),
                standing_onnx_path=str(standing_policy_path) if standing_policy_path else None,
                bam_ctrl=self.bam, use_projected_gravity=True, new_cmd_obs=True,
                roulade_onnx_path=str(self.roll_policy_path), roulade_duration=roll_duration)
        sessions = [self.policy.walking_session, *self.policy.behavior_sessions.values()]
        if self.policy.standing_session is not None: sessions.append(self.policy.standing_session)
        if self.model.nu != 14 or any(s.get_inputs()[0].shape != [1,61] or s.get_outputs()[0].shape != [1,14] for s in sessions):
            raise ValueError('Requires official 61-observation, 14-action models')
        self.trunk_id = self.model.body('trunk_base').id
        self.root_adr = self.policy._trunk_qpos_adr
        self.root_dof_adr = int(self.model.jnt_dofadr[self.model.joint('trunk_base_freejoint').id])
        joint_ids = self.model.actuator_trnid[:,0]
        self.joint_names = [self.model.joint(int(j)).name for j in joint_ids]
        if set(self.joint_names) != set(FOLD): raise ValueError('Unexpected actuated joint names')
        self.joint_limits = self.model.jnt_range[joint_ids].copy()
        # New covers physically interfere with original full FOLD. Use the
        # reviewed 78% STAND-to-FOLD pose; original geometry keeps its source pose.
        is_reference = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, 'ref_head_shell') >= 0
        self.fold_fraction = float(fold_fraction if fold_fraction is not None else (.78 if is_reference else 1.))
        full_fold = np.clip([FOLD[n] for n in self.joint_names], self.joint_limits[:,0], self.joint_limits[:,1])
        self.fold_targets = self.policy.default_pose + self.fold_fraction*(full_fold-self.policy.default_pose)
        self._initial_frictionloss = self.model.dof_frictionloss.copy()
        self._initial_damping = self.model.dof_damping.copy()
        self.reset()

    def _quiet(self):
        return nullcontext() if self.verbose else redirect_stdout(io.StringIO())

    @property
    def status(self):
        return {'mode': self.mode, 'time_s': float(self.data.time),
                'roll_time_left_s': max(0., float(self.policy.behavior_time_left)),
                'uprightness': self.uprightness(), 'heading_hold': self.heading_hold, 'heading_target_rad': self.heading_target, 'fold_fraction': self.fold_fraction}

    def reset(self):
        self.model.dof_frictionloss[:] = self._initial_frictionloss
        self.model.dof_damping[:] = self._initial_damping
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.root_adr:self.root_adr+7] = (0,0,.125,1,0,0,0)
        self.data.qpos[self.policy.joint_qpos_indices] = self.policy.default_pose
        self.policy.last_action.fill(0)
        self.policy.head_offset.fill(0)
        self.policy.body_cmd.fill(0)
        self.policy.behavior_mode = None
        self.policy.behavior_time_left = 0.
        self.policy.ground_pick_mode = self.policy.sit_mode = self.policy.slope_mode = False
        self.policy.current_policy = 'walking'
        self.policy.ort_session = self.policy.walking_session
        with self._quiet(): self.policy.set_vel_cmd(0,0,0)
        self.bam.reset(self.data.qpos)
        self.bam.last_ts = self.data.time
        self.policy.set_position_targets(self.policy.default_pose)
        self.mode = 'stand'
        self.heading_target = None
        self._transition_time = 0.
        self._transition_start = self.policy.default_pose.copy()
        self._transition_target = self.policy.default_pose.copy()
        mujoco.mj_forward(self.model, self.data)

    def trigger_roll(self):
        if self.mode not in ('stand', 'walk'): return False
        self.heading_target = None
        with self._quiet(): self.policy.trigger_behavior('roulade')
        self.mode = 'roll'
        return self.policy.behavior_mode == 'roulade'

    def toggle_fold(self):
        if self.mode == 'roll': return False
        self.heading_target = None
        going_down = self.mode not in ('folding', 'folded')
        self.mode = 'folding' if going_down else 'unfolding'
        self._transition_start = np.clip(self.bam.q_target.copy(), self.joint_limits[:,0], self.joint_limits[:,1])
        self._transition_target = self.fold_targets.copy() if going_down else self.policy.default_pose.copy()
        self._transition_time = 0.
        with self._quiet(): self.policy.set_vel_cmd(0,0,0)
        return True

    def step(self, command=(0.,0.,0.)):
        command = np.asarray(command, dtype=float)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError('Velocity must contain three finite numbers')
        command = np.clip(command, (-.4,-.3,-1.), (.4,.3,1.))
        if self.mode in ('folding','folded','unfolding'):
            self._transition_time += self.control_dt
            t = min(1., self._transition_time/self.fold_transition_s)
            blend = t*t*(3-2*t)
            targets = self._transition_start + blend*(self._transition_target-self._transition_start)
            targets = np.clip(targets, self.joint_limits[:,0], self.joint_limits[:,1])
            self.policy.set_position_targets(targets)
            # Policy history reflects the command actually sent during the hand-off.
            self.policy.last_action[:] = targets-self.policy.default_pose
            if t >= 1 and self.mode == 'folding': self.mode = 'folded'
            elif t >= 1 and self.mode == 'unfolding': self.mode = 'stand'
        else:
            if self.mode == 'roll': command = np.zeros(3)
            else:
                # Optional UI heading hold uses only the policy's normal yaw-command
                # input. Direct turns remain exact; no root state or force is changed.
                if self.heading_hold and abs(command[2]) < 1e-7 and np.linalg.norm(command[:2]) > .05:
                    if self.heading_target is None: self.heading_target = self.yaw()
                    error = math.atan2(math.sin(self.heading_target-self.yaw()), math.cos(self.heading_target-self.yaw()))
                    command[2] = np.clip(self.heading_gain*error, -1., 1.)
                else:
                    self.heading_target = None
                if not np.allclose(command, self.policy.vel_cmd, rtol=0, atol=1e-7):
                    with self._quiet(): self.policy.set_vel_cmd(*command)
            if self.mode != 'roll': self.mode = 'walk' if np.linalg.norm(command)>.05 else 'stand'
            action = self.policy.infer()
            if not np.isfinite(action).all(): raise RuntimeError('Non-finite policy action')
            self.policy.apply_action(action)
        warnings_before = self.data.warning.number.copy()
        for _ in range(self.substeps):
            self.bam.update()
            mujoco.mj_step(self.model, self.data)
        if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
            raise RuntimeError('Non-finite MuJoCo state')
        if np.any(self.data.warning.number > warnings_before):
            raise RuntimeError('MuJoCo physics warning')
        if self.mode == 'roll':
            with self._quiet(): self.policy.update_behavior(self.control_dt)
            if self.policy.behavior_mode is None: self.mode = 'stand'

    def uprightness(self):
        return float(self.data.xmat[self.trunk_id].reshape(3,3)[2,2])

    def yaw(self):
        rotation = self.data.xmat[self.trunk_id].reshape(3,3)
        return math.atan2(rotation[1,0], rotation[0,0])
