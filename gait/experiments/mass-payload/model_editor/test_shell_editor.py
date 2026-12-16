"""Real Tk/MuJoCo integration tests for shell display and inspection previews."""
from copy import deepcopy
import contextlib
import io
import json
from pathlib import Path
import tempfile
import threading
import time
import tkinter as tk
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

from editor import EditorApp
from model import defaults
from runtime import EditorSession
from parts import new_part
from shell_geometry import bounds_for_geoms, decorate_parts, shell_geom_info
from test_parts import write_cube


class ShellEditorTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)
        cube = self.folder / 'cube.stl'
        write_cube(cube)
        reference = EditorSession(Path('D:/Microduck'), self.folder / 'reference')
        with contextlib.redirect_stdout(io.StringIO()):
            sim = reference.apply(defaults())
        model, data = sim.model, sim.data
        parts = []
        for parent, name, size in (('trunk_base', '躯干外壳', [100, 100, 300]),
                                   ('jaw_soft', '头部外壳', [80, 80, 80]),
                                   ('jaw_soft', '头部纤维', [85, 85, 85]),
                                   ('ankle_left', '腿部外壳', [70, 70, 40])):
            parts.append(new_part('mesh', mesh_file=cube) | dict(
                parent=parent, name=name, size_mm=size, pos_mm=[0, 0, 0],
                mass_g=0., collision=False))
        self.parts = decorate_parts(parts, model, data)
        reference.close()
        self.root = tk.Tk()
        self.root.withdraw()
        with contextlib.redirect_stdout(io.StringIO()):
            self.app = EditorApp(self.root, Path('D:/Microduck'), self.folder / 'work',
                                 start_loop=False, initial_parts=self.parts)

    def tearDown(self):
        if hasattr(self, 'app'):
            self.app.close()
        elif hasattr(self, 'root'):
            self.root.destroy()
        self.tmp.cleanup()

    def report(self):
        import shell_inspection
        app = self.app
        qpos = app.session.sim.data.qpos.copy()
        qpos[0] += .05
        mapping = app._shell_geometry
        shell = next(gid for gid, info in mapping.items() if info['kind'] == 'shell')
        robot = next(gid for gid, info in mapping.items() if info['kind'] == 'robot')
        pair = dict(a_id=str(shell), b_id=str(robot), a_name='外壳', b_name='原型机',
                    regions=['head', 'torso'], status='crossing',
                    contacts=[[0., 0., .2]], sampled_clearance_mm=0., pair_type='shell_robot')
        return dict(model_signature=shell_inspection.model_signature(
                        app.session.values, app.session.parts, app.session.servos, app.session.grasp),
                    poses=[dict(name='当前姿态', qpos=app.session.sim.data.qpos.tolist(),
                                pairs=[], envelope_exposure={}),
                           dict(name='最严重姿态', qpos=qpos.tolist(), pairs=[pair], envelope_exposure={})],
                    summary=dict(worst_pose_index=1))

    def scene_rgba(self):
        return {int(geom.objid): geom.rgba.copy()
                for geom in self.app.renderer.scene.geoms[:self.app.renderer.scene.ngeom]
                if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM}

    def test_display_and_pose_preview_never_mutate_live_model(self):
        app = self.app
        self.assertTrue(hasattr(app, 'shell_panel'), 'Shell editor integration is missing')
        self.assertEqual(app.notebook.tab(app.notebook.select(), 'text'), '外壳')
        self.assertTrue(hasattr(app, 'shell_dimensions'))
        self.assertIn('原型机高', app.shell_dimensions.get())
        self.assertIn('外壳高', app.shell_dimensions.get())
        sim = app.session.sim
        rgba = sim.model.geom_rgba.copy()
        qpos = sim.data.qpos.copy()
        masses = sim.model.body_mass.copy()
        app.shell_panel.enabled.set(False)
        app.render_frame()
        shell_ids = shell_geom_info(sim.model, app.session.parts)
        self.assertTrue(all(self.scene_rgba()[gid][3] == 0 for gid in shell_ids))
        self.assertFalse(app.shell_enabled.get())
        app.shell_panel.enabled.set(True)
        app.shell_panel.fields['mode'].set('实色')
        app.shell_panel.fields['region'].set('头部')
        app.render_frame()
        colors = self.scene_rgba()
        for gid, info in shell_ids.items():
            if info['layer'] == 'fur':
                self.assertEqual(colors[gid][3], 0)
            elif info['region'] == 'head':
                self.assertEqual(colors[gid][3], 1)
            else:
                self.assertLess(colors[gid][3], .15)
        report = self.report()
        report['poses'][1]['pairs'][0]['contacts'] = [[i / 1000, 0., .2] for i in range(700)]
        app.shell_panel.fields['mode'].set('半透明')
        app.set_shell_report(report)
        np.testing.assert_array_equal(sim.data.qpos, qpos)
        self.assertIsNot(app._shell_preview_data, sim.data)
        np.testing.assert_allclose(app._shell_preview_data.qpos, report['poses'][1]['qpos'])
        app.render_frame()
        red_gid = int(report['poses'][1]['pairs'][0]['a_id'])
        self.assertGreater(self.scene_rgba()[red_gid][0], .9)
        self.assertLess(self.scene_rgba()[red_gid][1], .2)
        self.assertAlmostEqual(self.scene_rgba()[red_gid][3], .25)
        markers = [geom for geom in app.renderer.scene.geoms[:app.renderer.scene.ngeom]
                   if geom.objtype == mujoco.mjtObj.mjOBJ_UNKNOWN
                   and geom.type == mujoco.mjtGeom.mjGEOM_SPHERE]
        self.assertEqual(len(markers), 350)
        self.assertAlmostEqual(markers[-1].pos[0], .699, places=6)
        self.assertAlmostEqual(markers[-1].size[0], .0015, places=6)
        app.shell_action('live')
        self.assertIsNone(app._shell_preview_data)
        app.shell_panel.pose.set('当前姿态')
        app.shell_action('pose')
        np.testing.assert_array_equal(app._shell_preview_data.qpos, qpos)
        app.start_walking()
        self.assertIsNone(app._shell_preview_data)
        self.assertIsNone(app._shell_preview_pose)
        np.testing.assert_array_equal(sim.model.geom_rgba, rgba)
        np.testing.assert_array_equal(sim.model.body_mass, masses)
        np.testing.assert_array_equal(sim.data.qpos, qpos)
        self.assertFalse(app.dirty)

    def test_shell_scaling_fit_restore_and_report_invalidation(self):
        app = self.app
        self.assertTrue(hasattr(app, 'shell_panel'), 'Shell editor integration is missing')
        values = deepcopy(app.session.values)
        original = deepcopy(app.session.parts)
        robot_mass = app.session.sim.model.body_mass.copy()
        app.set_shell_report(self.report())
        app.shell_panel.fields['global_scale'].set('90')
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(app.shell_action('scale'))
        self.assertEqual(app.session.values, values)
        np.testing.assert_array_equal(app.session.sim.model.body_mass, robot_mass)
        self.assertIsNone(app._shell_report)
        self.assertEqual(app.session.parts[0]['shell_reference']['global_scale'], 90.)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(app.shell_action('fit27'))
        ids = list(shell_geom_info(app.session.sim.model, app.session.parts))
        low, high = bounds_for_geoms(app.session.sim.model, app.session.sim.data, ids)
        robot_ids = [gid for gid, info in app._shell_geometry.items() if info['kind'] == 'robot']
        robot_low, robot_high = bounds_for_geoms(app.session.sim.model, app.session.sim.data, robot_ids)
        self.assertAlmostEqual(high[2] - low[2], robot_high[2] - robot_low[2], places=6)
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(app.shell_action('restore'))
        self.assertEqual(app.session.parts, original)
        self.assertEqual(app.session.values, values)
        app.set_shell_report(self.report())
        target = self.folder / 'report.json'
        with patch('editor.filedialog.asksaveasfilename', return_value=str(target)):
            self.assertTrue(app.shell_action('save_report'))
        self.assertEqual(json.loads(target.read_text(encoding='utf-8'))['summary']['worst_pose_index'], 1)
        app.fields['torso_width'].set('1.05')
        self.assertIsNone(app._shell_report)
        self.assertIsNone(app._shell_preview_data)

    def test_overall_height_constraint_blocks_shell_edits_without_mutating_robot(self):
        app = self.app
        app.fields['overall_height_mm'].set('300')
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(app.apply())
        app.shell_panel.fields['global_scale'].set('72')
        values = deepcopy(app.session.values)
        parts = deepcopy(app.session.parts)
        pending_parts = app.parts_panel.get_parts()
        settings = app.shell_panel.get_settings()
        sim = app.session.sim
        arrays = {key: getattr(sim.model, key).copy()
                  for key in ('geom_size', 'geom_pos', 'body_pos', 'body_mass', 'body_inertia')}
        qpos = sim.data.qpos.copy()
        expected = '整体页目标高度约束会同时缩放原型机。请先将目标整体高度设为0并应用，再单独调整外壳。'
        for action in ('scale', 'fit27', 'restore'):
            with self.subTest(action=action), patch('editor.messagebox.showerror') as error:
                self.assertFalse(app.shell_action(action))
                self.assertIn(expected, error.call_args.args[1])
                self.assertIs(app.session.sim, sim)
                self.assertEqual(app.session.values, values)
                self.assertEqual(app.collect(), values)
                self.assertEqual(app.session.parts, parts)
                self.assertEqual(app.parts_panel.get_parts(), pending_parts)
                self.assertEqual(app.shell_panel.get_settings(), settings)
                np.testing.assert_array_equal(sim.data.qpos, qpos)
                for key, before in arrays.items():
                    np.testing.assert_array_equal(getattr(sim.model, key), before)
        app.shell_panel.enabled.set(False)
        self.assertFalse(app._shell_view['enabled'])
        self.assertGreater(app.render_frame().std(), 10.)

    def test_background_check_uses_snapshot_and_discards_stale_results(self):
        app = self.app
        self.assertTrue(hasattr(app, 'shell_panel'), 'Shell editor integration is missing')
        entered = threading.Event()
        release = threading.Event()
        threads = []
        report = self.report()
        original = app.session.sim.data.qpos.copy()
        def worker(*args, **kwargs):
            threads.append(threading.get_ident())
            np.testing.assert_array_equal(args[7], original)
            entered.set()
            release.wait(5)
            return report
        with patch('shell_inspection.run_check', side_effect=worker):
            self.assertTrue(app.shell_action('scan'))
            self.assertTrue(entered.wait(5))
            self.assertNotEqual(threads[0], threading.get_ident())
            self.assertTrue(app.shell_panel.buttons['scan'].instate(['disabled']))
            app.fields['torso_width'].set('1.05')
            release.set()
            until = time.monotonic() + 1
            while time.monotonic() < until:
                self.root.update()
                time.sleep(.01)
            self.assertIsNone(app._shell_report)
            self.assertIsNone(app._shell_preview_data)
            np.testing.assert_array_equal(app.session.sim.data.qpos, original)


if __name__ == '__main__':
    unittest.main(verbosity=2)
