"""Real-physics acceptance tests for the requested lower held posture."""
import unittest
import numpy as np

from duck_sim import Simulation


class CrouchPosture(unittest.TestCase):
    def test_default_holds_bent_legs_low_for_thirty_seconds(self):
        sim = Simulation()
        samples = []
        knee_ids = [sim.model.joint(name).qposadr[0]
                    for name in ("left_knee", "right_knee")]
        for i in range(1500):
            sim.step()
            if i >= 100:
                samples.append((sim.data.qpos[2], sim.uprightness(),
                                *abs(sim.data.qpos[knee_ids])))
        values = np.array(samples)
        self.assertLess(values[:, 0].max(), 0.10)
        self.assertGreater(values[:, 0].min(), 0.08)
        self.assertLess(values[:, 0].std(), 0.003)
        self.assertGreater(values[:, 1].min(), 0.98)
        self.assertGreater(values[:, 2:].min(), 0.6)
        self.assertAlmostEqual(sim.data.time, 30.0, places=6)

    def test_reset_restores_the_selected_crouch(self):
        sim = Simulation()
        initial = sim.data.qpos.copy()
        for _ in range(150):
            sim.step()
        sim.reset()
        np.testing.assert_allclose(sim.data.qpos, initial)
        np.testing.assert_allclose(sim.data.qvel, 0)
        self.assertEqual(sim.posture, "crouch")
        for _ in range(150):
            sim.step()
        self.assertLess(sim.data.qpos[2], 0.10)

    def test_walking_keys_do_not_override_crouch_hold(self):
        sim = Simulation()
        for _ in range(150):
            sim.step()
        origin = sim.data.qpos[:2].copy()
        for _ in range(150):
            sim.step((0.4, 0, 1.0))
        self.assertLess(np.linalg.norm(sim.data.qpos[:2] - origin), 0.005)
        self.assertLess(sim.data.qpos[2], 0.10)
        self.assertGreater(sim.uprightness(), 0.98)

    def test_switch_to_walk_and_back_preserves_both_behaviors(self):
        sim = Simulation()
        sim.set_posture("walk")
        for _ in range(100):
            sim.step()
        origin = sim.data.qpos[0]
        for _ in range(150):
            sim.step((0.4, 0, 0))
        self.assertGreater(sim.data.qpos[0] - origin, 0.2)
        sim.set_posture("crouch")
        for _ in range(150):
            sim.step()
        self.assertLess(sim.data.qpos[2], 0.10)
        self.assertGreater(sim.uprightness(), 0.98)
        with self.assertRaises(ValueError):
            sim.set_posture("unknown")
        self.assertEqual(sim.posture, "crouch")


if __name__ == "__main__":
    unittest.main()
