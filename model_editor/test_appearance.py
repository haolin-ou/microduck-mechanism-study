"""Color changes must survive persistence without changing physical behavior."""
import inspect
import json
from pathlib import Path
import tempfile
import unittest

import mujoco
import numpy as np

import model as editor

PROJECT = Path('D:/Microduck')


class AppearanceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)

    def test_region_colors_change_visuals_only_and_leave_physics_unchanged(self):
        self.assertIn('colors', inspect.signature(editor.build_scene).parameters)
        baseline = mujoco.MjModel.from_xml_path(str(editor.build_scene(PROJECT, self.path / 'before', editor.defaults())))
        colors = {'head': '#FF2200', 'torso': '#123456', 'feet': '#00AAFF'}
        changed = mujoco.MjModel.from_xml_path(str(editor.build_scene(PROJECT, self.path / 'after', editor.defaults(), colors=colors)))
        for field in ('body_mass', 'body_inertia', 'body_ipos', 'body_pos', 'geom_friction', 'geom_size', 'geom_pos', 'jnt_range'):
            np.testing.assert_array_equal(getattr(changed, field), getattr(baseline, field))
        for index in range(baseline.ngeom):
            original_id = baseline.geom_matid[index]
            current_id = changed.geom_matid[index]
            if original_id < 0:
                continue
            name = baseline.material(original_id).name
            if baseline.geom_group[index] == 2 and name == 'top_head_shell_material':
                np.testing.assert_allclose(changed.mat_rgba[current_id], [1, 34/255, 0, 1])
            elif baseline.geom_group[index] == 2 and name in ('left_shell_material', 'right_shell_material'):
                np.testing.assert_allclose(changed.mat_rgba[current_id], [18/255, 52/255, 86/255, 1])
            elif baseline.geom_group[index] == 2 and name in ('foot_left_material', 'foot_right_material', 'ankle_left_material', 'ankle_right_material', 'sole_left_material', 'sole_right_material'):
                np.testing.assert_allclose(changed.mat_rgba[current_id], [0, 170/255, 1, 1])
            else:
                np.testing.assert_array_equal(changed.mat_rgba[current_id], baseline.mat_rgba[original_id])

    def test_colored_preset_round_trip_and_legacy_original_colors(self):
        self.assertTrue(hasattr(editor, 'load_design'))
        values = editor.defaults() | {'head_scale': 1.7}
        colors = {'head': '#abcdef', 'mouth': '#ff0099'}
        target = self.path / '我的配色.json'
        editor.save_preset(target, values, colors=colors)
        self.assertEqual(editor.load_design(target), (values, {'head': '#ABCDEF', 'mouth': '#FF0099'}, []))
        self.assertEqual(editor.load_preset(target), values)
        payload = json.loads(target.read_text(encoding='utf-8'))
        payload['schema_version'] = 1
        payload.pop('colors')
        target.write_text(json.dumps(payload), encoding='utf-8')
        self.assertEqual(editor.load_design(target), (values, {}, []))

    def test_invalid_colors_rejected_before_writing_preset_or_scene(self):
        self.assertIn('colors', inspect.signature(editor.save_preset).parameters)
        target = self.path / 'existing.json'
        editor.save_preset(target, editor.defaults(), colors={'eyes': '#123456'})
        saved = target.read_bytes()
        for invalid in ({'unknown': '#FF0000'}, {'head': 'red'}, {'head': '#12345678'}, {'head': None}, []):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):
                    editor.save_preset(target, editor.defaults(), colors=invalid)
                self.assertEqual(target.read_bytes(), saved)
                with self.assertRaises(ValueError):
                    editor.build_scene(PROJECT, self.path / 'bad-scene', editor.defaults(), colors=invalid)
                self.assertFalse((self.path / 'bad-scene').exists())
