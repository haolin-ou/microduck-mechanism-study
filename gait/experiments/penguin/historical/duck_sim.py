"""Local Microduck simulator using the official policy and BAM physics."""
from __future__ import annotations

import argparse
from functools import lru_cache
import importlib.util
import json
import math
from pathlib import Path
import sys
import time

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent
UPSTREAM = ROOT / "vendor" / "microduck_rl"
DEFAULT_SCENE = UPSTREAM / "src/mjlab_microduck/robot/microduck/scene.xml"
DEFAULT_POLICY = ROOT / "policies/velstand.onnx"


@lru_cache(maxsize=1)
def load_official_controller():
    path = UPSTREAM / "scripts/infer_policy.py"
    if not path.is_file():
        raise FileNotFoundError("Official sources missing. Run setup.cmd first.")
    spec = importlib.util.spec_from_file_location("microduck_cpu_infer", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Simulation:
    """One duck; official 200 Hz physics and 50 Hz policy control."""

    control_dt = 0.02
    substeps = 4

    def __init__(self, scene=DEFAULT_SCENE, policy_path=DEFAULT_POLICY):
        for path in (Path(scene), Path(policy_path)):
            if not path.is_file():
                raise FileNotFoundError(f"Missing resource: {path}. Run setup.cmd.")
        official = load_official_controller()
        actuator = official.load_bam_model(official.BAM_KP_FW, 7.4, None)
        self.model, self.data, self.bam, _ = official.load_mujoco_with_bam(
            str(scene), actuator, 0.005, 0.1, official.BAM_VIN_MIN
        )
        self.policy = official.PolicyInference(
            self.model, self.data, walking_onnx_path=str(policy_path),
            bam_ctrl=self.bam, use_projected_gravity=True, new_cmd_obs=True,
        )
        session = self.policy.walking_session
        if (session.get_inputs()[0].shape != [1, 61]
                or session.get_outputs()[0].shape != [1, 14]
                or self.model.nu != 14):
            raise ValueError("Expected the official 61-observation, 14-action policy/model.")
        self.trunk_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "trunk_base"
        )
        self.reset()

    def reset(self):
        mujoco.mj_resetData(self.model, self.data)
        adr = self.policy._trunk_qpos_adr
        self.data.qpos[adr:adr + 7] = (0, 0, 0.125, 1, 0, 0, 0)
        self.data.qpos[self.policy.joint_qpos_indices] = self.policy.default_pose
        self.policy.last_action.fill(0)
        self.policy.head_offset.fill(0)
        self.policy.body_cmd.fill(0)
        self.policy.set_vel_cmd(0, 0, 0)
        self.bam.reset(self.data.qpos)
        self.policy.set_position_targets(self.policy.default_pose)
        mujoco.mj_forward(self.model, self.data)

    def step(self, command=(0.0, 0.0, 0.0)):
        command = np.asarray(command, dtype=float)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError("Velocity must contain three finite numbers.")
        command = np.clip(command, (-0.3, -0.2, -1.5), (0.3, 0.2, 1.5))
        self.policy.set_vel_cmd(*command)
        action = self.policy.infer()
        if not np.isfinite(action).all():
            raise RuntimeError("Policy returned non-finite actions; simulation stopped.")
        self.policy.apply_action(action)
        warnings_before = self.data.warning.number.copy()
        for _ in range(self.substeps):
            self.bam.update()
            mujoco.mj_step(self.model, self.data)
        if not (np.isfinite(self.data.qpos).all() and np.isfinite(self.data.qvel).all()):
            raise RuntimeError("Non-finite physics state; press R after correcting the cause.")
        if np.any(self.data.warning.number > warnings_before):
            raise RuntimeError("MuJoCo reported a physics warning; inspect the scene or policy.")

    def uprightness(self):
        return float(self.data.xmat[self.trunk_id].reshape(3, 3)[2, 2])

    def yaw(self):
        rotation = self.data.xmat[self.trunk_id].reshape(3, 3)
        return math.atan2(rotation[1, 0], rotation[0, 0])


def verify_simulation():
    """Measure actual rollouts, including direction and orientation."""
    sim = Simulation()
    cases = {
        "stand": ((0, 0, 0), 5.0),
        "forward": ((0.15, 0, 0), 5.0),
        "backward": ((-0.15, 0, 0), 5.0),
        "turn_left": ((0, 0, 0.6), 4.0),
    }
    report = {"mujoco": mujoco.__version__, "control_hz": 50, "scenarios": {}}
    for name, (command, duration) in cases.items():
        sim.reset()
        for _ in range(100):
            sim.step()
        origin = sim.data.qpos[:3].copy()
        start_yaw = sim.yaw()
        min_upright = 1.0
        started = time.perf_counter()
        for _ in range(round(duration / sim.control_dt)):
            sim.step(command)
            min_upright = min(min_upright, sim.uprightness())
        displacement = sim.data.qpos[:3] - origin
        yaw_change = math.atan2(
            math.sin(sim.yaw() - start_yaw), math.cos(sim.yaw() - start_yaw)
        )
        passed = min_upright > 0.7
        if name == "stand":
            passed = passed and float(np.linalg.norm(displacement[:2])) < 0.20
        elif name == "forward":
            passed = passed and displacement[0] > 0.2
        elif name == "backward":
            passed = passed and displacement[0] < -0.2
        elif name == "turn_left":
            passed = passed and yaw_change > 0.5
        report["scenarios"][name] = {
            "duration_s": duration,
            "command": list(command),
            "displacement_m": displacement.tolist(),
            "yaw_change_rad": yaw_change,
            "minimum_uprightness": min_upright,
            "real_time_factor": duration / (time.perf_counter() - started),
            "passed": bool(passed),
        }
    report["passed"] = all(case["passed"] for case in report["scenarios"].values())
    output = ROOT / "artifacts/verification.json"
    output.parent.mkdir(exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    if not report["passed"]:
        raise RuntimeError(f"A rollout failed. See {output}")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Run headless standing/walking tests")
    parser.add_argument("--preview", type=Path, help="Save a rendered preview, then close the window")
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    args = parser.parse_args()
    if args.check:
        verify_simulation()
    else:
        from duck_viewer import run
        run(Simulation(scene=args.scene), max_frames=180 if args.preview else None,
            screenshot=args.preview)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        import traceback
        details = traceback.format_exc()
        output = ROOT / "artifacts"
        output.mkdir(exist_ok=True)
        (output / "last-error.txt").write_text(details, encoding="utf-8")
        print(details, file=sys.stderr)
        print(f"Could not run Microduck: {error}", file=sys.stderr)
        sys.exit(1)
