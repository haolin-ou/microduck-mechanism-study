"""Physical acceptance for slower original-policy walking."""
import contextlib
import io
import unittest
import mujoco
import numpy as np
from duck_sim import Simulation

def make_sim(mode="tempo"):
    with contextlib.redirect_stdout(io.StringIO()):
        return Simulation(posture=mode)

def foot_loads(sim):
    floor = sim.model.geom("floor").id
    feet = [sim.model.geom(side + "_foot_collision").id for side in ("left", "right")]
    loads = np.zeros(2)
    force = np.zeros(6)
    for i, contact in enumerate(sim.data.contact):
        pair = {int(contact.geom1), int(contact.geom2)}
        for j, foot in enumerate(feet):
            if pair == {floor, foot}:
                mujoco.mj_contactForce(sim.model, sim.data, i, force)
                loads[j] += max(float(force[0]), 0)
    return loads

class TempoTests(unittest.TestCase):
    def test_actual_touchdowns_are_slower_and_alternate(self):
        sim = make_sim()
        np.testing.assert_allclose(sim.model.opt.gravity, [0, 0, -9.81])
        self.assertAlmostEqual(sim.model.opt.timestep, .005)
        for _ in range(100):
            sim.step()
        for _ in range(200):
            sim.step((.4, 0, 0))
        start = sim.data.qpos[:2].copy()
        times, contacts = [], []
        for _ in range(800):
            sim.step((.4, 0, 0))
            self.assertGreater(sim.uprightness(), .96)
            times.append(sim.data.time)
            contacts.append(foot_loads(sim) > .05)
        t, c = np.array(times), np.array(contacts)
        rates = []
        for j in range(2):
            strikes = np.flatnonzero(c[1:, j] & ~c[:-1, j]) + 1
            self.assertGreater(len(strikes), 15)
            periods = np.diff(t[strikes])
            self.assertLess(np.std(periods), .08)
            rates.append(1 / periods.mean())
        self.assertGreater(sum(rates), 2.7)
        self.assertLess(sum(rates), 3.15)
        self.assertLess(abs(rates[0] - rates[1]), .06)
        self.assertGreater(np.linalg.norm(sim.data.qpos[:2] - start), .5)

    def test_release_after_varied_step_phases_stops(self):
        sim = make_sim()
        for _ in range(100):
            sim.step()
        for duration in (.4, 1., 2.3, 5.):
            for _ in range(round(duration / sim.control_dt)):
                sim.step((.4, 0, 0))
                self.assertGreater(sim.uprightness(), .96)
            before_stop = sim.data.qpos[:2].copy()
            for _ in range(200):
                sim.step()
                self.assertGreater(sim.uprightness(), .96)
            self.assertLess(np.linalg.norm(sim.data.qvel[:2]), .02)
            self.assertLess(np.linalg.norm(sim.data.qpos[:2] - before_stop), .10)

    def test_reset_after_other_modes_repeats_fresh_motion(self):
        fresh, reused = make_sim(), make_sim()
        for _ in range(83):
            reused.step((.4, 0, 0))
        reused.set_posture("penguin")
        for _ in range(50):
            reused.step((.4, 0, 0))
        reused.set_posture("walk")
        for _ in range(70):
            reused.step((.4, 0, 0))
        reused.set_posture("tempo")
        for _ in range(250):
            fresh.step((.4, 0, 0))
            reused.step((.4, 0, 0))
        np.testing.assert_allclose(fresh.data.qpos, reused.data.qpos, atol=1e-10)
        np.testing.assert_allclose(fresh.data.qvel, reused.data.qvel, atol=1e-10)

    def test_unsupported_direction_does_not_start_forward_motion(self):
        sim, stopped = make_sim(), make_sim()
        for _ in range(100):
            sim.step()
            stopped.step()
        for command in ((-.4, 0, 0), (0, .3, 0), (0, 0, 1)):
            for _ in range(20):
                sim.step(command)
                stopped.step()
        np.testing.assert_allclose(sim.data.qpos, stopped.data.qpos, atol=1e-10)

if __name__ == "__main__":
    unittest.main()
