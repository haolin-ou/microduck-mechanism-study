"""Integration contracts for the parameter editor, independent of Tk."""
import contextlib
import io
from pathlib import Path
import tempfile
import unittest

import numpy as np

from runtime import EditorSession


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.session = EditorSession(Path('D:/Microduck'), Path(self.tmp.name))

    def tearDown(self):
        self.session.close()
        self.tmp.cleanup()

    def apply(self, **changes):
        from model import defaults
        values = defaults()
        values.update(changes)
        with contextlib.redirect_stdout(io.StringIO()):
            self.session.apply(values, 'tempo')
        return self.session.sim

    def test_default_stands_and_walks_with_original_controller(self):
        sim = self.apply()
        for _ in range(100):
            sim.step()
        self.assertGreater(sim.uprightness(), .9)
        start = sim.data.qpos[:2].copy()
        for _ in range(150):
            sim.step((.4, 0, 0))
        self.assertTrue(np.isfinite(sim.data.qpos).all())
        self.assertGreater(np.linalg.norm(sim.data.qpos[:2] - start), .01)

    def test_failed_apply_preserves_active_simulation_and_values(self):
        sim = self.apply()
        previous = self.session.values.copy()
        invalid = previous | {'torso_mass_scale': float('nan')}
        with self.assertRaises(ValueError):
            self.session.apply(invalid, 'tempo')
        self.assertIs(self.session.sim, sim)
        self.assertEqual(self.session.values, previous)
        sim.step()

    def test_changed_geometry_is_grounded_and_reset_is_repeatable(self):
        sim = self.apply(leg_scale=1.1, foot_scale=1.1)
        heights = self.session.foot_clearances()
        self.assertTrue(all(-.0001 <= x <= .012 for x in heights), heights)
        qpos = sim.data.qpos.copy()
        for _ in range(30):
            sim.step()
        self.session.reset()
        np.testing.assert_allclose(sim.data.qpos, qpos, atol=1e-9)

    def test_mass_changes_and_new_model_does_not_accumulate_scaling(self):
        baseline = self.apply()
        mass0 = float(baseline.model.body_mass.sum())
        changed = self.apply(torso_mass_scale=1.4)
        mass1 = float(changed.model.body_mass.sum())
        self.assertGreater(mass1, mass0)
        restored = self.apply()
        self.assertAlmostEqual(float(restored.model.body_mass.sum()), mass0, places=9)


if __name__ == '__main__':
    unittest.main(verbosity=2)
