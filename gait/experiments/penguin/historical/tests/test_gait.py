"""Acceptance of actual low walking, rather than only a moving pose."""
import unittest
import numpy as np
from duck_sim import Simulation


class PenguinGaitTests(unittest.TestCase):
    def make_sim(self):
        try:
            return Simulation(posture="penguin")
        except ValueError as error:
            self.fail(f"Penguin gait mode is unavailable: {error}")

    def test_walks_low_and_alternates_single_foot_support(self):
        sim = self.make_sim()
        for _ in range(100):
            sim.step()
        origin = sim.data.qpos[:2].copy()
        foot_geoms = [sim.model.geom(name).id for name in
                      ("left_foot_collision", "right_foot_collision")]
        support = [0, 0]
        for _ in range(400):
            sim.step((0.4, 0, 0))
            self.assertGreater(sim.uprightness(), 0.97)
            self.assertGreater(sim.data.qpos[2], 0.08)
            self.assertLess(sim.data.qpos[2], 0.10)
            touching = {int(g) for c in sim.data.contact for g in (c.geom1, c.geom2)}
            for i in range(2):
                if foot_geoms[i] in touching and foot_geoms[1-i] not in touching:
                    support[i] += 1
            self.assertTrue(np.all(sim.data.ctrl <= sim.model.actuator_forcerange[:, 1] + 1e-9))
            self.assertTrue(np.all(sim.data.ctrl >= sim.model.actuator_forcerange[:, 0] - 1e-9))
        self.assertGreater(sim.data.qpos[0] - origin[0], 0.1)
        self.assertGreater(min(support), 10)

    def test_repeated_starts_and_releases_stop_in_low_posture(self):
        sim = self.make_sim()
        for _ in range(100):
            sim.step()
        for duration in (1.0, 2.3, 5.0):
            for _ in range(round(duration / sim.control_dt)):
                sim.step((0.4, 0, 0))
            start_braking = sim.data.qpos[:2].copy()
            for _ in range(200):
                sim.step()
                self.assertGreater(sim.uprightness(), 0.97)
            self.assertLess(np.linalg.norm(sim.data.qvel[:2]), 0.01)
            self.assertLess(np.linalg.norm(sim.data.qpos[:2] - start_braking), 0.05)
            self.assertLess(sim.data.qpos[2], 0.10)

    def test_returning_from_other_modes_repeats_fresh_gait(self):
        fresh = self.make_sim()
        reused = self.make_sim()
        for _ in range(120):
            reused.step((0.4, 0, 0))
        reused.set_posture("walk")
        for _ in range(70):
            reused.step((0.4, 0, 0))
        reused.set_posture("penguin")
        for _ in range(200):
            fresh.step((0.4, 0, 0))
            reused.step((0.4, 0, 0))
        np.testing.assert_allclose(fresh.data.qpos, reused.data.qpos, atol=1e-10)
        np.testing.assert_allclose(fresh.data.qvel, reused.data.qvel, atol=1e-10)


if __name__ == "__main__":
    unittest.main()
