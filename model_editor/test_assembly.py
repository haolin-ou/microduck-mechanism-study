"""Assembly must reach physics, persistence and the existing editor workflow."""
import contextlib
import inspect
import io
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import mujoco
import numpy as np
import tkinter as tk

import model
from runtime import EditorSession
from editor import EditorApp

PROJECT = Path('D:/Microduck')


def wing():
    return dict(id='a'*32, name='测试翅膀', kind='wing', parent='trunk_base',
                pos_mm=[0, 55, 10], rot_deg=[0, 0, 0], size_mm=[55, 12, 80],
                mass_g=10, thickness_mm=2, color='#44BBFF', collision=True, mesh_file='')


class AssemblyTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)

    def test_runtime_attached_mass_moves_with_parent_and_runs_existing_controller(self):
        self.assertIn('parts', inspect.signature(EditorSession.apply).parameters)
        session = EditorSession(PROJECT, self.folder)
        self.addCleanup(session.close)
        with contextlib.redirect_stdout(io.StringIO()):
            baseline = session.apply(model.defaults())
            mass = baseline.model.body_mass.sum()
            parts = [wing(), wing() | {'id': 'b'*32, 'pos_mm': [0, -55, 10]}]
            sim = session.apply(model.defaults(), parts=parts)
            self.assertAlmostEqual(sim.model.body_mass.sum(), mass + .02, places=8)
            self.assertEqual(sim.model.nq, baseline.model.nq)
            self.assertEqual(sim.model.nu, baseline.model.nu)
            for _ in range(60):
                sim.step((.2, 0, 0))
            self.assertTrue(np.isfinite(sim.data.qpos).all())
            saved = session.parts.copy()
            with self.assertRaises(ValueError):
                session.apply(model.defaults(), parts=[wing() | {'mass_g': -1}])
            self.assertIs(session.sim, sim)
            self.assertEqual(session.parts, saved)

    def test_preset_packages_imported_stl_and_reads_old_schemes(self):
        self.assertIn('parts', inspect.signature(model.save_preset).parameters)
        original = self.folder / '翅膀原文件.stl'
        shutil.copyfile(PROJECT / 'vendor/microduck_rl/src/mjlab_microduck/robot/microduck/assets/leg.stl', original)
        parts = [wing() | {'kind': 'mesh', 'mesh_file': str(original)}]
        target = self.folder / '带零件方案.json'
        model.save_preset(target, model.defaults(), {'head': '#33AAFF'}, parts=parts)
        original.unlink()
        values, colors, loaded = model.load_design(target)
        self.assertTrue(Path(loaded[0]['mesh_file']).is_file())
        scene = model.build_scene(PROJECT, self.folder / 'scene', values, colors=colors, parts=loaded)
        compiled = mujoco.MjModel.from_xml_path(str(scene))
        self.assertGreater(compiled.body_mass.sum(), .74)
        payload = json.loads(target.read_text(encoding='utf-8'))
        self.assertEqual(payload['schema_version'], 5)
        for version in (1, 2):
            payload['schema_version'] = version
            payload.pop('parts', None)
            target.write_text(json.dumps(payload), encoding='utf-8')
            self.assertEqual(model.load_design(target)[2], [])

    def test_widgets_add_edit_delete_and_saved_assembly_roundtrip(self):
        root = tk.Tk()
        root.withdraw()
        with contextlib.redirect_stdout(io.StringIO()):
            app = EditorApp(root, PROJECT, self.folder / 'work', start_loop=False)
            try:
                self.assertTrue(hasattr(app, 'parts_panel'))
                mass = app.session.sim.model.body_mass.sum()
                app.parts_panel.add_wings()
                self.assertEqual(len(app.parts_panel.get_parts()), 2)
                app.parts_panel.fields['pos_z'].set('25')
                app.parts_panel.fields['mass_g'].set('12')
                self.assertTrue(app.apply())
                self.assertAlmostEqual(app.session.sim.model.body_mass.sum(), mass + .022, places=8)
                self.assertEqual(app.session.parts[-1]['pos_mm'][2], 25)
                target = self.folder / '翅膀.json'
                with patch('editor.filedialog.asksaveasfilename', return_value=str(target)):
                    app.save()
                app.restore_defaults()
                self.assertEqual(app.session.parts, [])
                with patch('editor.filedialog.askopenfilename', return_value=str(target)):
                    app.load()
                self.assertEqual(len(app.session.parts), 2)
                app.parts_panel.remove_selected()
                self.assertEqual(len(app.parts_panel.get_parts()), 1)
                self.assertTrue(app.apply())
                self.assertGreater(app.render_frame().std(), 10)
            finally:
                app.close()

    def test_selection_and_reopening_parts_preserve_numeric_precision(self):
        from parts_panel import PartsPanel
        root = tk.Tk()
        root.withdraw()
        try:
            panel = PartsPanel(root, lambda: None, lambda: None)
            first = wing() | {'mass_g': 12.3456789, 'pos_mm': [12.3456789, 55, 10]}
            second = wing() | {'id': 'b'*32}
            panel.set_parts([first, second])
            panel._show(0)
            parts = panel.get_parts()
            self.assertEqual(parts[0]['mass_g'], 12.3456789)
            self.assertEqual(parts[0]['pos_mm'][0], 12.3456789)
            panel._show(1)
            target = self.folder / 'precise-parts.json'
            model.save_preset(target, model.defaults(), parts=panel.get_parts())
            panel.set_parts(model.load_design(target)[2])
            panel._show(0)
            self.assertEqual(panel.get_parts()[0], first)
        finally:
            root.update_idletasks()
            root.destroy()
