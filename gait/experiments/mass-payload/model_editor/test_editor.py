"""Widget-level smoke test of the actual Tk/MuJoCo editor."""
import contextlib
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import tkinter as tk

from editor import EditorApp
from model import defaults, load_preset


class EditorTests(unittest.TestCase):
    def test_color_picker_apply_save_load_and_restore(self):
        with tempfile.TemporaryDirectory() as folder:
            root = tk.Tk()
            root.withdraw()
            with contextlib.redirect_stdout(io.StringIO()):
                app = EditorApp(root, Path('D:/Microduck'), Path(folder), start_loop=False)
                try:
                    self.assertTrue(hasattr(app, 'appearance_panel'))
                    mass = app.session.sim.model.body_mass.copy()
                    original_frame = app.render_frame()
                    with patch('appearance_panel.colorchooser.askcolor', return_value=((255, 0, 128), '#ff0080')):
                        app.appearance_panel.choose('head')
                    self.assertTrue(app.dirty)
                    self.assertEqual(app.appearance_panel.get_colors(), {'head': '#FF0080'})
                    self.assertTrue(app.apply())
                    self.assertEqual(app.session.colors, {'head': '#FF0080'})
                    self.assertTrue((app.session.sim.model.body_mass == mass).all())
                    self.assertGreater(abs(app.render_frame().astype(float) - original_frame).sum(), 1000)
                    target = Path(folder) / '配色.json'
                    with patch('editor.filedialog.asksaveasfilename', return_value=str(target)):
                        app.save()
                    app.restore_defaults()
                    self.assertEqual(app.session.colors, {})
                    with patch('editor.filedialog.askopenfilename', return_value=str(target)):
                        app.load()
                    self.assertEqual(app.session.colors, {'head': '#FF0080'})
                    self.assertFalse(app.dirty)
                    with patch('appearance_panel.colorchooser.askcolor', return_value=(None, None)):
                        app.appearance_panel.choose('feet')
                    self.assertFalse(app.dirty)
                    self.assertEqual(app.session.colors, {'head': '#FF0080'})
                    app.fields['leg_scale'].set('-1')
                    with patch('editor.messagebox.showerror'):
                        self.assertFalse(app.apply())
                    self.assertEqual(app.session.colors, {'head': '#FF0080'})
                    app.fields['leg_scale'].set('1')
                    self.assertTrue(app.apply())
                    with patch('editor.filedialog.askdirectory', return_value=folder), patch('editor.messagebox.showinfo'):
                        app.export_scene()
                    from model import load_design
                    exported = next(Path(folder).glob('microduck-*/parameters.json'))
                    self.assertEqual(load_design(exported)[1], {'head': '#FF0080'})
                finally:
                    app.close()

    def test_precise_saved_values_and_unicode_export_reopen_grounded(self):
        with tempfile.TemporaryDirectory() as folder:
            base = Path(folder)
            export = base / '中文导出'
            export.mkdir()
            root = tk.Tk()
            root.withdraw()
            with contextlib.redirect_stdout(io.StringIO()):
                app = EditorApp(root, Path('D:/Microduck'), base / 'work', start_loop=False)
                try:
                    app.set_fields(defaults() | {'leg_scale': 1.2, 'foot_scale': 1.25, 'torso_width': 1.0004})
                    self.assertTrue(app.apply())
                    self.assertEqual(app.session.values['torso_width'], 1.0004)
                    with patch('editor.filedialog.askdirectory', return_value=str(export)), patch('editor.messagebox.showinfo'):
                        app.export_scene()
                    bundle = next(export.iterdir())
                    values = load_preset(bundle / 'parameters.json')
                    instructions = (bundle / 'README.txt').read_text(encoding='utf-8')
                    self.assertIn('--preset', instructions)
                    self.assertNotIn('duck_sim.py --scene', instructions)
                finally:
                    app.close()
                root = tk.Tk()
                root.withdraw()
                app = EditorApp(root, Path('D:/Microduck'), base / '中文工作目录', start_loop=False,
                                initial_values=values, initial_colors={'eyes': '#AABBCC'})
                try:
                    self.assertEqual(app.session.values['torso_width'], 1.0004)
                    self.assertAlmostEqual(min(app.session.foot_clearances()), .003, places=6)
                    self.assertGreater(app.render_frame().std(), 10)
                    self.assertEqual(app.session.colors, {'eyes': '#AABBCC'})
                finally:
                    app.close()

    def test_apply_restore_and_real_viewport(self):
        with tempfile.TemporaryDirectory() as folder:
            root = tk.Tk()
            root.withdraw()
            with contextlib.redirect_stdout(io.StringIO()):
                app = EditorApp(root, Path('D:/Microduck'), Path(folder), start_loop=False)
                root.update()
                self.assertIsNotNone(app.session.sim)
                self.assertFalse(app.running)
                old_mass = app.session.sim.model.body_mass.sum()
                app.fields['torso_mass_scale'].set('1.30')
                app.mark_dirty()
                self.assertTrue(app.dirty)
                self.assertTrue(app.apply())
                self.assertFalse(app.dirty)
                self.assertGreater(app.session.sim.model.body_mass.sum(), old_mass)
                frame = app.render_frame()
                self.assertEqual(frame.shape, (600, 900, 3))
                self.assertGreater(frame.std(), 10)
                app.start_walking()
                for _ in range(10):
                    app.advance(.02)
                self.assertGreater(app.session.sim.data.time, 0)
                app.pause()
                t = app.session.sim.data.time
                app.advance(.05)
                self.assertEqual(app.session.sim.data.time, t)
                app.restore_defaults()
                self.assertAlmostEqual(app.session.sim.model.body_mass.sum(), old_mass, places=7)
                self.assertFalse(app.running)
                app.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
