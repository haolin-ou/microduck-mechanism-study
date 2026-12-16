"""Geometry, dynamics, and persistence contracts for the MJCF editor."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

try:
    import model as editor
except ModuleNotFoundError:
    editor = None


PROJECT = Path('D:/Microduck')
SOURCE = PROJECT / 'vendor/microduck_rl/src/mjlab_microduck/robot/microduck'


def compiled(path):
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def mesh_points(model, data, geom_id):
    mesh_id = model.geom_dataid[geom_id]
    start = model.mesh_vertadr[mesh_id]
    count = model.mesh_vertnum[mesh_id]
    vertices = model.mesh_vert[start:start + count].astype(float)
    return vertices @ data.geom_xmat[geom_id].reshape(3, 3).T + data.geom_xpos[geom_id]


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(editor, 'model.py implementation is not available yet')
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.output = Path(self.tmp.name)

    def build(self, **changes):
        values = editor.defaults() | changes
        scene = editor.build_scene(PROJECT, self.output, values)
        return scene, compiled(scene)

    def test_defaults_preserve_original_physics_and_source_files(self):
        paths = [SOURCE / 'scene.xml', SOURCE / 'robot_groundcontact.xml', SOURCE / 'assets/leg.stl']
        before = [hashlib.sha256(p.read_bytes()).digest() for p in paths]
        original, _ = compiled(SOURCE / 'scene.xml')
        _, (result, _) = self.build()
        self.assertEqual(result.nu, 14)
        self.assertEqual(result.nq, original.nq)
        self.assertEqual(result.neq, original.neq)
        for field in ('body_pos', 'body_quat', 'body_mass', 'body_ipos', 'body_inertia',
                      'jnt_pos', 'jnt_axis', 'jnt_range', 'geom_pos', 'geom_quat', 'geom_friction'):
            np.testing.assert_allclose(getattr(result, field), getattr(original, field),
                                       rtol=1e-10, atol=1e-12, err_msg=field)
        self.assertEqual(before, [hashlib.sha256(p.read_bytes()).digest() for p in paths])

    def test_leg_scaling_moves_knee_and_ankle_anchors_and_preserves_axes(self):
        original, _ = compiled(SOURCE / 'scene.xml')
        _, (result, _) = self.build(leg_scale=1.2)
        for name in ('leg', 'leg_2', 'ankle_left', 'ankle_right'):
            np.testing.assert_allclose(result.body(name).pos, original.body(name).pos * 1.2)
        for name in ('upper_leg_left', 'upper_leg_right', 'leg', 'leg_2'):
            self.assertAlmostEqual(float(result.body(name).mass[0]),
                                   float(original.body(name).mass[0]) * 1.2**3, places=9)
        for name in ('ankle_left', 'ankle_right'):
            self.assertAlmostEqual(float(result.body(name).mass[0]),
                                   float(original.body(name).mass[0]), places=9)
        np.testing.assert_allclose(result.jnt_axis, original.jnt_axis)
        np.testing.assert_allclose(result.jnt_range, original.jnt_range)

    def test_torso_affine_scale_transforms_rotated_battery_mesh(self):
        original, old_data = compiled(SOURCE / 'scene.xml')
        _, (result, new_data) = self.build(torso_depth=1.2, torso_width=.9)
        old_mesh_id = original.mesh('np_f970').id
        geom_id = next(i for i in range(original.ngeom)
                       if original.geom_dataid[i] == old_mesh_id)
        scale = np.diag([1.2, .9, 1.])
        pivot = old_data.xpos[original.body('trunk_base').id]
        expected = (mesh_points(original, old_data, geom_id) - pivot) @ scale.T + pivot
        actual = mesh_points(result, new_data, geom_id)
        np.testing.assert_allclose(actual.min(axis=0), expected.min(axis=0), atol=2e-7)
        np.testing.assert_allclose(actual.max(axis=0), expected.max(axis=0), atol=2e-7)

    def test_foot_scale_changes_contact_mesh_and_sensor_about_ankle(self):
        original, old_data = compiled(SOURCE / 'scene.xml')
        _, (result, new_data) = self.build(foot_scale=1.2)
        for side in ('left', 'right'):
            geom_id = original.geom(f'{side}_foot_collision').id
            ankle_id = original.body(f'ankle_{side}').id
            pivot = old_data.xpos[ankle_id]
            expected = (mesh_points(original, old_data, geom_id) - pivot) * 1.2 + pivot
            actual = mesh_points(result, new_data, geom_id)
            np.testing.assert_allclose(actual.min(axis=0), expected.min(axis=0), atol=2e-7)
            np.testing.assert_allclose(actual.max(axis=0), expected.max(axis=0), atol=2e-7)
            np.testing.assert_allclose(result.site(f'{side}_foot').pos,
                                       original.site(f'{side}_foot').pos * 1.2)

    def test_torso_mass_com_and_affine_inertia_match_second_moment_math(self):
        original, _ = compiled(SOURCE / 'scene.xml')
        _, (result, _) = self.build(torso_width=1.2, torso_depth=.9,
                                   torso_mass_scale=1.4, torso_com_x_mm=5, torso_com_z_mm=-4)
        old = original.body('trunk_base')
        new = result.body('trunk_base')
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, old.iquat)
        rotation = rotation.reshape(3, 3)
        inertia = rotation @ np.diag(old.inertia) @ rotation.T
        second = np.trace(inertia) / 2 * np.eye(3) - inertia
        scale = np.diag([.9, 1.2, 1])
        second = np.linalg.det(scale) * 1.4 * scale @ second @ scale.T
        expected_inertia = np.trace(second) * np.eye(3) - second
        mujoco.mju_quat2Mat(rotation.reshape(9), new.iquat)
        actual_inertia = rotation @ np.diag(new.inertia) @ rotation.T
        np.testing.assert_allclose(actual_inertia, expected_inertia, rtol=1e-7, atol=1e-12)
        np.testing.assert_allclose(new.ipos, scale @ old.ipos + [.005, 0, -.004])
        self.assertAlmostEqual(float(new.mass[0]), float(old.mass[0]) * .9 * 1.2 * 1.4)

    def test_hip_spacing_is_symmetric_and_head_is_anchored_at_roll_joint(self):
        original, _ = compiled(SOURCE / 'scene.xml')
        _, (result, _) = self.build(hip_offset_mm=8, head_scale=1.2)
        for name, sign in (('yaw2roll', 1), ('bearing_roll', -1)):
            np.testing.assert_allclose(result.body(name).pos,
                                       original.body(name).pos + [0, sign * .008, 0])
        np.testing.assert_allclose(result.body('jaw_soft').pos, original.body('jaw_soft').pos)
        np.testing.assert_allclose(result.body('jaw_soft').ipos, original.body('jaw_soft').ipos * 1.2)
        np.testing.assert_allclose(result.site('head_camera').pos, original.site('head_camera').pos * 1.2)

    def test_combined_extremes_compile_with_positive_inertia_and_no_physics_warning(self):
        for bound in ('minimum', 'maximum'):
            values = {p.key: getattr(p, bound) for p in editor.PARAMETERS}
            # Aggregate targets constrain combinations rather than independent ranges.
            values.update(overall_height_mm=0., overall_mass_g=0.)
            path = editor.build_scene(PROJECT, self.output / bound, values)
            model, data = compiled(path)
            self.assertTrue((model.body_mass[1:] > 0).all())
            self.assertTrue((model.body_inertia[1:] > 0).all())
            self.assertEqual(model.nu, 14)
            self.assertEqual(model.neq, 0)
            for _ in range(20):
                mujoco.mj_step(model, data)
            self.assertTrue(np.isfinite(data.qpos).all())
            self.assertFalse(data.warning.number.any(), data.warning.number)
            for name in ('floor', 'left_foot_collision', 'right_foot_collision'):
                self.assertAlmostEqual(float(model.geom(name).friction[0]), values['friction'])

    def test_validation_and_schema_versioned_preset_round_trip(self):
        for changes in ({'bad_key': 1}, {'leg_scale': float('nan')}, {'head_scale': float('inf')},
                        {'foot_scale': -1}, {'torso_width': True}, {'leg_scale': '1.1'}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                editor.validate(editor.defaults() | changes)
        expected = editor.defaults() | {'head_scale': 1.2, 'torso_com_x_mm': 3.}
        path = self.output / 'preset.json'
        editor.save_preset(path, expected)
        self.assertEqual(editor.load_preset(path), expected)
        payload = json.loads(path.read_text(encoding='utf-8'))
        self.assertEqual(payload['schema_version'], 5)
        payload['schema_version'] = 999
        path.write_text(json.dumps(payload), encoding='utf-8')
        with self.assertRaises(ValueError):
            editor.load_preset(path)

    def test_refuses_geometry_changes_when_source_has_closed_chain_constraints(self):
        source = self.output / 'custom_project' / editor._RELATIVE_SOURCE
        source.mkdir(parents=True)
        robot = ET.parse(SOURCE / 'robot_groundcontact.xml')
        ET.SubElement(robot.getroot().find('equality'), 'connect',
                      {'body1': 'leg', 'body2': 'trunk_base', 'anchor': '0 0 0'})
        robot.write(source / 'robot_groundcontact.xml')
        (source / 'scene.xml').write_bytes((SOURCE / 'scene.xml').read_bytes())
        with self.assertRaisesRegex(ValueError, '闭环'):
            editor.build_scene(self.output / 'custom_project', self.output / 'new_model',
                               editor.defaults() | {'leg_scale': 1.1})

    def test_refuses_output_inside_original_assets(self):
        with self.assertRaises(ValueError):
            editor.build_scene(PROJECT, SOURCE / 'assets/generated', editor.defaults())


if __name__ == '__main__':
    unittest.main(verbosity=2)
