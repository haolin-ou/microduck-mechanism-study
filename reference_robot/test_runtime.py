"""Behavior and physics contract tests; use the untouched original scene as baseline."""
from pathlib import Path
import importlib.util
import inspect
import math
import unittest
import numpy as np

HERE = Path(__file__).resolve().parent
SOURCE_SCENE = Path('D:/Microduck/vendor/microduck_rl/src/mjlab_microduck/robot/microduck/scene.xml')

class RuntimeContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runtime = None
        spec = importlib.util.find_spec('runtime')
        if spec is not None:
            import runtime
            cls.runtime = runtime

    def make_sim(self):
        self.assertIsNotNone(self.runtime, 'ReferenceSimulation runtime must exist')
        return self.runtime.ReferenceSimulation(scene=SOURCE_SCENE)

    def test_reset_erases_controller_history_and_reproduces_initial_state(self):
        sim = self.make_sim()
        initial = sim.data.qpos.copy()
        for _ in range(10): sim.step((0.2, 0, 0))
        sim.trigger_roll()
        sim.step()
        sim.reset()
        np.testing.assert_allclose(sim.data.qpos, initial, atol=1e-12)
        np.testing.assert_array_equal(sim.policy.last_action, np.zeros(14))
        self.assertEqual(sim.mode, 'stand')
        self.assertEqual(sim.data.time, 0)
        self.assertIsNone(sim.policy.behavior_mode)

    def test_real_standing_integrates_without_forces_warnings_or_invalid_state(self):
        sim = self.make_sim()
        for _ in range(100): sim.step()
        self.assertAlmostEqual(sim.data.time, 2.0, places=9)
        self.assertTrue(np.isfinite(sim.data.qpos).all())
        self.assertTrue(np.isfinite(sim.data.qvel).all())
        self.assertGreater(sim.uprightness(), .85)
        self.assertTrue((sim.data.warning.number == 0).all())
        self.assertTrue((sim.data.xfrc_applied == 0).all())
        self.assertLessEqual(float(np.abs(sim.data.actuator_force).max()), .964)

    def test_roll_trigger_only_changes_controller_and_rejects_retrigger(self):
        sim = self.make_sim()
        state = sim.data.qpos.copy()
        self.assertTrue(sim.trigger_roll())
        np.testing.assert_array_equal(sim.data.qpos, state)
        self.assertEqual(sim.mode, 'roll')
        self.assertFalse(sim.trigger_roll())
        self.assertFalse(sim.toggle_fold())
        for _ in range(51): sim.step()
        self.assertEqual(sim.mode, 'roll')
        for _ in range(50): sim.step()
        self.assertEqual(sim.mode, 'stand')
        self.assertIsNone(sim.policy.behavior_mode)

    def test_fold_targets_smooth_bounded_and_reset_cancels_transition(self):
        sim = self.make_sim()
        before = sim.data.qpos.copy()
        self.assertTrue(sim.toggle_fold())
        np.testing.assert_array_equal(sim.data.qpos, before)
        self.assertEqual(sim.mode, 'folding')
        self.assertFalse(sim.trigger_roll())
        prior = sim.bam.q_target.copy()
        for _ in range(100):
            sim.step()
            self.assertLessEqual(float(np.abs(sim.bam.q_target - prior).max()), .05)
            self.assertTrue((sim.bam.q_target >= sim.joint_limits[:, 0]-1e-7).all())
            self.assertTrue((sim.bam.q_target <= sim.joint_limits[:, 1]+1e-7).all())
            prior = sim.bam.q_target.copy()
        self.assertFalse(np.array_equal(sim.data.qpos, before))
        self.assertEqual(sim.mode, 'folded')
        self.assertTrue(sim.toggle_fold())
        self.assertEqual(sim.mode, 'unfolding')
        sim.reset()
        self.assertEqual(sim.mode, 'stand')

    def test_trace_exposes_turning_and_actual_body_forward_motion(self):
        from verify_motion import Trace
        sim = self.make_sim()
        trace = Trace(sim)
        trace.run(.2, (.4, 0, 0))
        metrics = trace.metrics()
        self.assertIn('body_forward_travel_m', metrics)
        self.assertIn('yaw_change_rad', metrics)
        self.assertIn('body_pitch_integral_rad', metrics)
        self.assertGreaterEqual(metrics['path_length_m'], abs(metrics['body_forward_travel_m'])-1e-9)

    def test_default_roll_duration_is_validated_two_seconds(self):
        sim = self.make_sim()
        self.assertEqual(sim.policy.behavior_durations['roulade'], 2.)

    def test_optional_heading_hold_corrects_yaw_through_policy_command(self):
        self.assertIsNotNone(self.runtime)
        self.assertIn('heading_hold', inspect.signature(self.runtime.ReferenceSimulation).parameters)
        sim = self.runtime.ReferenceSimulation(scene=SOURCE_SCENE, heading_hold=True)
        for _ in range(100): sim.step()
        initial_yaw = sim.yaw()
        for _ in range(500): sim.step((.4, 0, 0))
        error = math.atan2(math.sin(sim.yaw()-initial_yaw), math.cos(sim.yaw()-initial_yaw))
        self.assertLess(abs(error), .15)
        self.assertGreater(sim.data.qpos[sim.root_adr], 1.)
        self.assertTrue((sim.data.xfrc_applied == 0).all())
        self.assertLess(float(np.abs(sim.policy.vel_cmd[2])), 1.01)
        sim.step((.4, 0, .5))
        self.assertAlmostEqual(float(sim.policy.vel_cmd[2]), .5)
        sim.reset()
        self.assertIsNone(sim.heading_target)

    def test_safe_fold_fraction_interpolates_motor_targets_without_pose_writes(self):
        self.assertIsNotNone(self.runtime)
        self.assertIn('fold_fraction', inspect.signature(self.runtime.ReferenceSimulation).parameters)
        sim = self.runtime.ReferenceSimulation(scene=SOURCE_SCENE, fold_fraction=.8)
        full = np.clip([self.runtime.FOLD[n] for n in sim.joint_names], sim.joint_limits[:,0], sim.joint_limits[:,1])
        expected = sim.policy.default_pose + .8*(full-sim.policy.default_pose)
        np.testing.assert_allclose(sim.fold_targets, expected)
        before = sim.data.qpos.copy()
        sim.toggle_fold()
        np.testing.assert_array_equal(before, sim.data.qpos)
        self.assertEqual(sim.fold_fraction, .8)
        with self.assertRaises(ValueError):
            self.runtime.ReferenceSimulation(scene=SOURCE_SCENE, fold_fraction=1.1)

    def test_reference_default_fold_has_reviewed_clearance_margin(self):
        sim = self.runtime.ReferenceSimulation()
        self.assertEqual(sim.fold_fraction, .78)
        self.assertEqual(self.make_sim().fold_fraction, 1.)
        initial = sim.data.qpos.copy()
        sim.trigger_roll()
        sim.reset()
        np.testing.assert_allclose(sim.data.qpos, initial)
        self.assertEqual(sim.model.nu, 14)
        self.assertGreater(sim.model.nq, 21)

    def test_bad_command_rejected_before_physics_advances(self):
        sim = self.make_sim()
        for cmd in [(1, 2), (float('nan'), 0, 0), (0, 0, float('inf'))]:
            with self.assertRaises(ValueError): sim.step(cmd)
        self.assertEqual(sim.data.time, 0)

class RotationMetrics(unittest.TestCase):
    def test_recovery_ground_contact_cannot_mask_airborne_maneuver(self):
        import verify_motion
        self.assertTrue(hasattr(verify_motion, 'active_maneuver_metrics'))
        samples = [dict(time_s=i*.02, contacts=dict(any=i>50, head=False, body=False)) for i in range(1,201)]
        active = verify_motion.active_maneuver_metrics(samples, 1., .02)
        self.assertEqual(active['ground_contact_fraction'], 0.)
        self.assertEqual(active['samples'], 50)

    def test_start_stop_does_not_pass_when_robot_never_started(self):
        import verify_motion
        self.assertTrue(hasattr(verify_motion, 'start_stop_passed'), 'Start-stop must require actual movement')
        metrics = dict(minimum_uprightness=1., stop_speeds_m_s=[0.]*10,
                       cycle_forward_travel_m=[0.]*10, single_support_s=[0.,0.])
        self.assertFalse(verify_motion.start_stop_passed(metrics))


    def test_rotation_integrates_full_turn_and_does_not_count_wrapped_oscillation(self):
        spec = importlib.util.find_spec('verify_motion')
        self.assertIsNotNone(spec, 'Continuous rotation verification must exist')
        from verify_motion import rotation_increment
        def ry(a):
            c, s = math.cos(a), math.sin(a)
            return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        angles = np.linspace(0, 2*math.pi, 101)
        total = sum(rotation_increment(ry(a), ry(b), np.array([0., 1., 0.])) for a, b in zip(angles, angles[1:]))
        self.assertAlmostEqual(total, 2*math.pi, places=8)
        oscillation = [3.1, 3.2, 3.1, 3.2, 3.1]
        total = sum(rotation_increment(ry(a), ry(b), np.array([0., 1., 0.])) for a,b in zip(oscillation, oscillation[1:]))
        self.assertAlmostEqual(total, 0., places=8)

if __name__ == '__main__': unittest.main(verbosity=2)
