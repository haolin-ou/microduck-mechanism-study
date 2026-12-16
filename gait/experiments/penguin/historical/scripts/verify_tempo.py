"""Verify chick-style short steps against the previous tempo and original walk."""
from pathlib import Path
import contextlib
import io
import json
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from duck_sim import ROOT, Simulation
from duck_tempo import WalkingTempo
from gait_measurement import GaitRecorder


def run_mode(mode, duration, old_config=None):
    with contextlib.redirect_stdout(io.StringIO()):
        sim = Simulation(posture=mode)
        if old_config is not None:
            sim.tempo = WalkingTempo(old_config)
            sim.reset()
        for _ in range(100):
            sim.step()
        minimum_up = 1.
        with GaitRecorder(sim) as recorder:
            for _ in range(round(duration / sim.control_dt)):
                sim.step((.4, 0, 0))
                minimum_up = min(minimum_up, sim.uprightness())
        report = recorder.summarize()
        stop_origin = sim.data.qpos[:2].copy()
        for _ in range(200):
            sim.step()
            minimum_up = min(minimum_up, sim.uprightness())
    report.update({
        "mode": mode, "walking_duration_s": duration,
        "minimum_uprightness_including_start_stop": minimum_up,
        "stopped_speed_m_s": float(np.linalg.norm(sim.data.qvel[:2])),
        "stop_drift_cm": float(np.linalg.norm(sim.data.qpos[:2] - stop_origin) * 100),
    })
    report["passed"] = bool(
        minimum_up > .96 and report["alternating_fraction"] > .95
        and report["forward_speed_m_s"] > .03
        and report["step_interval_s"]["sd"] < .08
        and report["stopped_speed_m_s"] < .02 and report["stop_drift_cm"] < 10)
    if mode == "tempo" and old_config is None:
        report["passed"] = report["passed"] and (
            2.8 < report["step_length_cm"]["mean"] < 3.6
            and 3.1 < report["cadence_steps_s"] < 3.7
            and .08 < report["forward_speed_m_s"] < .14
            and report["minimum_uprightness"] > .98
            and max(report["maximum_sole_clearance_cm_left_right"]) < 2.1)
        report["rapid_repress"] = rapid_repress(sim)
        report["passed"] = report["passed"] and report["rapid_repress"]["passed"]
        np.savez_compressed(ROOT / "artifacts/chick-walk-recording.npz",
                            data=np.asarray(recorder.rows))
    return report


def rapid_repress(sim):
    minimum_up = 1.
    with contextlib.redirect_stdout(io.StringIO()):
        for walk_s, stop_s in [(.4, .08), (.4, .12), (.8, .3), (1.1, .2), (2.3, .5)] * 3:
            for _ in range(round(walk_s / sim.control_dt)):
                sim.step((.4, 0, 0))
                minimum_up = min(minimum_up, sim.uprightness())
            for _ in range(round(stop_s / sim.control_dt)):
                sim.step()
                minimum_up = min(minimum_up, sim.uprightness())
        origin = sim.data.qpos[:2].copy()
        for _ in range(200):
            sim.step()
            minimum_up = min(minimum_up, sim.uprightness())
    speed = float(np.linalg.norm(sim.data.qvel[:2]))
    drift = float(np.linalg.norm(sim.data.qpos[:2] - origin))
    return {"cycles": 15, "minimum_uprightness": minimum_up,
            "stopped_speed_m_s": speed, "stop_drift_cm": drift * 100,
            "passed": minimum_up > .96 and speed < .02 and drift < .1}


def main():
    previous = ROOT / "poses/tempo-before-chick.json"
    report = {
        "method": {
            "sampling_hz": 200, "contact_normal_force_threshold_N": .05,
            "merged_contact_gap_s": .03, "warmup_excluded_s": 4,
            "step_length": "Difference between successive opposite-foot collision-mesh centroids at touchdown, projected on mean heading; not same-foot stride length.",
            "cadence": "Both feet combined: number of inter-touchdown intervals divided by their total time.",
            "clearance": "Lowest collision-mesh vertex above the floor.",
            "physics": "Normal gravity, free root, 200 Hz MuJoCo contacts and original BAM.",
            "reference_limit": "Chick-inspired design target, not calibrated measurements of biological chicks."
        },
        "original": run_mode("walk", 20.),
        "previous_tempo": run_mode("tempo", 60., previous),
        "chick": run_mode("tempo", 60.),
    }
    before = report["previous_tempo"]["step_length_cm"]["mean"]
    after = report["chick"]["step_length_cm"]["mean"]
    report["step_length_reduction_percent"] = 100 * (1 - after / before)
    report["passed"] = all(report[key]["passed"] for key in ("original", "previous_tempo", "chick"))
    (ROOT / "artifacts/tempo-verification.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    if not report["passed"]:
        raise RuntimeError("Chick walk physical verification failed.")
    return report


if __name__ == "__main__":
    main()
