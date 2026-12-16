"""Named joint targets held by a torque-limited simulation position servo."""
import json
from pathlib import Path

import numpy as np

DEFAULT_CROUCH = Path(__file__).resolve().parent / "poses/crouch.json"


class CrouchHold:
    """Hold a bent-leg pose under gravity, without a walking policy or root lock.

    This simulation-only servo is separate from BAM's walking motor model.
    Targets are in actuator order. All physical steps retain the model's
    gravity, contacts, joint limits, and actuator torque bounds.
    """
    kp = 3.0  # Nm/rad
    kd = 0.04  # Nm/(rad/s)

    def __init__(self, model, path=DEFAULT_CROUCH):
        config = json.loads(Path(path).read_text(encoding="utf-8"))
        joint_ids = model.actuator_trnid[:, 0]
        names = [model.joint(int(j)).name for j in joint_ids]
        degrees = config["joint_degrees"]
        if set(degrees) != set(names):
            raise ValueError("Crouch pose must name every actuated joint exactly once.")
        self.targets = np.deg2rad(np.array([degrees[name] for name in names], dtype=float))
        limits = model.jnt_range[joint_ids]
        if (not np.isfinite(self.targets).all()
                or np.any(self.targets < limits[:, 0])
                or np.any(self.targets > limits[:, 1])):
            raise ValueError("Crouch joint angles must be finite and within model limits.")
        self.root_height = float(config["root_height_m"])
        if not np.isfinite(self.root_height) or not 0 < self.root_height < 1:
            raise ValueError("Crouch root_height_m must be finite and between 0 and 1 metre.")
        self.qpos_indices = model.jnt_qposadr[joint_ids]
        self.qvel_indices = model.jnt_dofadr[joint_ids]
        self.torque_limits = model.actuator_forcerange.copy()

    def apply(self, data):
        error = self.targets - data.qpos[self.qpos_indices]
        torque = self.kp * error - self.kd * data.qvel[self.qvel_indices]
        data.ctrl[:] = np.clip(torque, self.torque_limits[:, 0], self.torque_limits[:, 1])
