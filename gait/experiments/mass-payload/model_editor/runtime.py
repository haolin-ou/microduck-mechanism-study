"""Transactional model replacement using the project's existing controller."""
from __future__ import annotations

from pathlib import Path
import shutil
import sys
import tempfile
import uuid

import mujoco
import numpy as np
from appearance import validate_colors
from parts import validate_parts
from servos import validate_servos, configure_motors, motor_masses
from measurements import visible_size_mm
from grasp_config import validate as validate_grasp
from grasp import GraspController


class EditorSession:
    def __init__(self, project_root: Path, work_root: Path):
        self.project_root = Path(project_root).resolve()
        self.work_root = Path(work_root).resolve()
        # Windows MuJoCo opens MJCF/mesh paths through a narrow C API. A project
        # may have a Chinese directory name; keep generated runtime files in an
        # ASCII temp directory in that case. Preset JSON still supports Unicode.
        self._temporary_root = None
        if sys.platform == 'win32' and not str(self.work_root).isascii():
            self._temporary_root = tempfile.TemporaryDirectory(prefix='microduck-editor-')
            self.work_root = Path(self._temporary_root.name).resolve()
        self.work_root.mkdir(parents=True, exist_ok=True)
        self.sim = None
        self.values = None
        self.colors = {}
        self.parts = []
        self.servos = {}
        self.summary = {}
        self.grasp = validate_grasp()
        self.scene_path = None
        self._builds = []
        if not (self.project_root / 'duck_sim.py').is_file():
            raise FileNotFoundError('找不到 Microduck 仿真项目：' + str(self.project_root))
        sys.path.insert(0, str(self.project_root))
        from duck_sim import Simulation

        class GroundedSimulation(Simulation):
            def reset(self):
                super().reset()
                floor = self.model.geom('floor').id
                distances = [mujoco.mj_geomDistance(
                    self.model, self.data, floor, self.model.geom(name).id, 1.0, None
                ) for name in ('left_foot_collision', 'right_foot_collision')]
                # The source root height is specific to the original leg length.
                # Set the lowest sole just above the floor without changing joints.
                self.data.qpos[self.policy._trunk_qpos_adr + 2] += .003 - min(distances)
                mujoco.mj_forward(self.model, self.data)
                if hasattr(self,'grasp'):self.grasp.reset()

            def step(self,command=(0.,0.,0.)):
                grasp=getattr(self,'grasp',None)
                if grasp is not None:grasp.before_step()
                tempo=self.tempo
                saved=None
                if tempo is not None and grasp is not None and grasp.mode!='idle':
                    saved=(tempo.head_roll_gain,tempo.forward_command,tempo.startup_forward_command)
                    # Explicit neck control owns the head while active.
                    tempo.head_roll_gain=0.
                    if grasp.held and command[0]>0:
                        tempo.forward_command=float(command[0])
                        tempo.startup_forward_command=float(command[0])
                try:super().step(command)
                finally:
                    if saved is not None:
                        tempo.head_roll_gain,tempo.forward_command,tempo.startup_forward_command=saved
                if grasp is not None:grasp.after_step()

        self._simulation_class = GroundedSimulation

    def apply(self, values, posture='tempo', colors=None, parts=None, servos=None, grasp=None):
        from model import build_scene, validate
        checked = validate(values)
        checked_colors = validate_colors(colors)
        checked_parts = validate_parts(parts)
        checked_servos = validate_servos(servos)
        checked_grasp = validate_grasp(grasp)
        stage = self.work_root / ('build-' + uuid.uuid4().hex)
        stage.mkdir()
        self._builds.append(stage)
        try:
            path = build_scene(self.project_root, stage, checked, colors=checked_colors, parts=checked_parts, servos=checked_servos, grasp=checked_grasp)
            sim = self._simulation_class(scene=path, posture=posture)
            configure_motors(sim, checked_servos)
            sim.grasp = GraspController(sim, checked_grasp)
            scale = float(sim.model.numeric('editor_overall_scale').data[0])
            summary = dict(size_mm=visible_size_mm(sim.model, sim.data),
                           mass_g=float(sim.model.body_mass.sum()*1000)-(checked_grasp['mass_g'] if checked_grasp['enabled'] else 0.),
                           servo_mass_g=motor_masses(checked, checked_servos, scale))
            if not np.isfinite(sim.data.qpos).all():
                raise ValueError('模型初始姿态无效，请缩小改动幅度。')
        except Exception:
            self._remove_build(stage)
            raise
        self.sim, self.values, self.scene_path = sim, checked.copy(), path
        self.colors = checked_colors.copy()
        self.parts = checked_parts
        self.servos = checked_servos
        self.grasp = checked_grasp
        self.summary = summary
        return sim

    def reset(self):
        if self.sim is not None:
            self.sim.reset()

    def foot_clearances(self):
        if self.sim is None:
            return []
        sim = self.sim
        floor = sim.model.geom('floor').id
        return [float(mujoco.mj_geomDistance(
            sim.model, sim.data, floor, sim.model.geom(name).id, 1.0, None
        )) for name in ('left_foot_collision', 'right_foot_collision')]

    def prune(self):
        """Call after releasing any renderer referencing the previous model."""
        current = self.scene_path.parent if self.scene_path else None
        for stage in list(self._builds):
            if stage != current:
                self._remove_build(stage)

    def _remove_build(self, path):
        path = Path(path).resolve()
        if path.parent != self.work_root or not path.name.startswith('build-'):
            raise ValueError('拒绝清理工作目录外的文件。')
        if path.exists():
            shutil.rmtree(path)
        if path in self._builds:
            self._builds.remove(path)

    def close(self):
        self.sim = None
        self.scene_path = None
        for stage in list(self._builds):
            self._remove_build(stage)
        if self._temporary_root is not None:
            self._temporary_root.cleanup()
