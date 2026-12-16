"""Small, forward-only waddling gait for the flat-ground Microduck scene."""
import json
from pathlib import Path

import mujoco
import numpy as np

DEFAULT_GAIT = Path(__file__).resolve().parent / "poses/penguin.json"


class PenguinGait:
    """Track low foot trajectories with joint servos and physical contacts.

    Only joint torques are applied during stepping. The free root is never
    moved or pinned. This is a tuned flat-ground demonstration, not a
    biological penguin model or a general terrain/navigation controller.
    """
    kp = 6.0
    kd = 0.08
    samples = 200
    swing_fraction = 0.30
    swing_start = 0.10

    def __init__(self, model, crouch, path=DEFAULT_GAIT):
        config = json.loads(Path(path).read_text(encoding="utf-8"))
        self.period = float(config["period_s"])
        self.travel = float(config["foot_travel_m"])
        self.lift = float(config["foot_lift_m"])
        self.sway = float(config["hip_sway_rad"])
        self.ramp = float(config["ramp_s"])
        values = np.array([self.period, self.travel, self.lift, self.sway, self.ramp])
        if not np.isfinite(values).all() or np.any(values <= 0):
            raise ValueError("Penguin gait parameters must be positive finite numbers.")
        self.base = crouch.targets.copy()
        self.qpos_indices = crouch.qpos_indices
        self.qvel_indices = crouch.qvel_indices
        self.torque_limits = crouch.torque_limits
        names = [model.joint(int(j)).name for j in model.actuator_trnid[:, 0]]
        self.left = np.array([names.index("left_" + part) for part in ("hip_pitch", "knee", "ankle")])
        self.right = np.array([names.index("right_" + part) for part in ("hip_pitch", "knee", "ankle")])
        self.roll = np.array([names.index("left_hip_roll"), names.index("right_hip_roll")])
        if not np.allclose(self.base[self.left], -self.base[self.right], atol=1e-6):
            raise ValueError("Penguin gait requires mirrored left/right crouch leg targets.")
        if not np.allclose(self.base[self.roll], 0, atol=1e-6):
            raise ValueError("Penguin gait requires neutral hip roll in the crouch pose.")
        self.table = self._make_table(model, crouch.root_height)
        limits = model.jnt_range[model.actuator_trnid[:, 0]]
        for columns, targets in ((self.left, self.table), (self.right, -self.table)):
            if np.any(targets < limits[columns, 0]) or np.any(targets > limits[columns, 1]):
                raise ValueError("Penguin foot path exceeds the leg joint limits.")
        if np.any(-self.sway < limits[self.roll, 0]) or np.any(self.sway > limits[self.roll, 1]):
            raise ValueError("Penguin hip sway exceeds the hip roll limits.")
        self.dt = float(model.opt.timestep)
        self.reset()

    def _make_table(self, model, root_height):
        probe = mujoco.MjData(model)
        root_adr = int(model.joint("trunk_base_freejoint").qposadr[0])
        probe.qpos[root_adr:root_adr + 7] = (0, 0, root_height, 1, 0, 0, 0)
        probe.qpos[self.qpos_indices] = self.base
        foot = model.body("ankle_left").id
        mujoco.mj_forward(model, probe)
        origin = probe.xpos[foot].copy()
        orientation = probe.xmat[foot].reshape(3, 3).copy()

        def error(angles, target):
            probe.qpos[self.qpos_indices[self.left]] = angles
            mujoco.mj_forward(model, probe)
            rotation = probe.xmat[foot].reshape(3, 3) @ orientation.T
            # Scale rotation to a comparable leg-length residual.
            return np.array([probe.xpos[foot, 0] - target[0],
                             probe.xpos[foot, 2] - target[2],
                             np.arctan2(rotation[0, 2], rotation[2, 2]) * 0.05])

        angles = self.base[self.left].copy()
        table = []
        for phase in np.arange(self.samples) / self.samples:
            u = (phase - self.swing_start) % 1.0
            if u < self.swing_fraction:
                f = u / self.swing_fraction
                x = self.travel * (-0.5 + f * f * (3 - 2 * f))
                z = self.lift * np.sin(np.pi * f) ** 2
            else:
                x = self.travel * (0.5 - (u - self.swing_fraction) / (1 - self.swing_fraction))
                z = 0.0
            target = origin + np.array([x, 0.0, z])
            for _ in range(8):
                residual = error(angles, target)
                if np.linalg.norm(residual) < 1e-8:
                    break
                jacobian = np.column_stack([
                    (error(angles + np.eye(3)[j] * 1e-5, target) - residual) / 1e-5
                    for j in range(3)
                ])
                try:
                    angles -= np.linalg.solve(jacobian, residual)
                except np.linalg.LinAlgError as exc:
                    raise ValueError("Penguin leg pose is singular; restore the supplied pose.") from exc
            if not np.isfinite(angles).all() or np.linalg.norm(error(angles, target)) > 1e-6:
                raise ValueError("Penguin foot trajectory is unreachable from this crouch pose.")
            table.append(angles.copy())
        return np.array(table)

    def reset(self):
        self.phase = 0.0
        self.envelope = 0.0

    def apply(self, data, moving):
        self.envelope = float(np.clip(
            self.envelope + (self.dt / self.ramp if moving else -self.dt / self.ramp), 0, 1
        ))
        weight = self.envelope ** 2 * (3 - 2 * self.envelope)
        target = self.base.copy()
        if self.envelope > 0:
            self.phase = (self.phase + self.dt / self.period) % 1.0
            for indices, phase, sign in ((self.left, self.phase, 1),
                                         (self.right, (self.phase + 0.5) % 1.0, -1)):
                sample = phase * self.samples
                index = int(sample)
                f = sample - index
                target[indices] = sign * ((1-f) * self.table[index]
                                         + f * self.table[(index+1) % self.samples])
            target[self.roll] = -self.sway * np.sin(2 * np.pi * self.phase)
            target = self.base + weight * (target - self.base)
        else:
            self.phase = 0.0
        torque = self.kp * (target - data.qpos[self.qpos_indices]) - self.kd * data.qvel[self.qvel_indices]
        data.ctrl[:] = np.clip(torque, self.torque_limits[:, 0], self.torque_limits[:, 1])
