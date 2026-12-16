"""Integration contracts for the official model and pretrained controller."""
import importlib.util
import unittest
import numpy as np


class SimulationContract(unittest.TestCase):
    def test_simulation_entrypoint_exists(self):
        self.assertIsNotNone(importlib.util.find_spec("duck_sim"),
                             "The runnable simulation entry point is missing")

    def test_policy_and_model_match(self):
        from duck_sim import Simulation
        sim = Simulation()
        self.assertEqual(sim.model.nu, 14)
        self.assertEqual(sim.policy.get_observations().shape, (61,))
        self.assertEqual(sim.policy.infer().shape, (14,))
        self.assertEqual(sim.policy.walking_session.get_inputs()[0].shape, [1, 61])

    def test_stands_and_walks_without_falling(self):
        from duck_sim import Simulation
        sim = Simulation()
        for _ in range(100):
            sim.step((0, 0, 0))
        self.assertGreater(sim.uprightness(), 0.8)
        origin = sim.data.qpos[:2].copy()
        for _ in range(200):
            sim.step((0.15, 0, 0))
            self.assertTrue(np.isfinite(sim.data.qpos).all())
        self.assertGreater(sim.data.qpos[0] - origin[0], 0.15)
        self.assertGreater(sim.uprightness(), 0.75)

    def test_reset_restores_reproducible_state(self):
        from duck_sim import Simulation
        sim = Simulation()
        initial = sim.data.qpos.copy()
        for _ in range(20):
            sim.step((0.15, 0, 0.3))
        sim.reset()
        np.testing.assert_allclose(sim.data.qpos, initial)
        np.testing.assert_allclose(sim.data.qvel, 0)
        np.testing.assert_allclose(sim.policy.last_action, 0)
        self.assertEqual(sim.data.time, 0)

    def test_rejects_nonfinite_commands(self):
        from duck_sim import Simulation
        sim = Simulation()
        with self.assertRaises(ValueError):
            sim.step((float("nan"), 0, 0))


if __name__ == "__main__":
    unittest.main()
