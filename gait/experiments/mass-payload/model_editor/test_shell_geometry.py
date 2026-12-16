"""Shell proportions use immutable references without changing the robot core."""
from copy import deepcopy
import hashlib
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

import model as editor
import parts
from test_parts import compile_xml, write_cube

try:
    import shell_geometry as shell
except ModuleNotFoundError:
    shell = None

PROJECT = Path('D:/Microduck')
SOURCE = PROJECT / 'vendor/microduck_rl/src/mjlab_microduck/robot/microduck'


def miniature():
    return ET.fromstring('''<mujoco><compiler angle="degree"/>
      <worldbody><body name="trunk_base" pos="0.02 0.03 0.12" euler="0 0 90">
        <geom name="core" type="box" size=".01 .02 .03"/>
        <body name="neck"><body name="neck_pitch"><body name="yaw_roll_motion">
          <body name="jaw_soft" pos="0.02 0 0.03"><site name="mouth_tip"/></body>
        </body></body></body>
        <body name="yaw2roll"><body name="hip_l"><body name="upper_leg_left">
          <body name="leg"><body name="ankle_left" pos="0 .04 -.08"/></body>
        </body></body></body>
        <body name="bearing_roll"><body name="ankle_right" pos="0 -.04 -.08"/></body>
      </body></worldbody></mujoco>''')


class ShellGeometryTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(shell, 'The shell_geometry implementation is not available yet')
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)
        self.source = self.folder / 'cube.stl'
        write_cube(self.source)
        self.model, self.data = compile_xml(miniature())

    def part(self, parent='trunk_base', name='Surface'):
        return parts.new_part('mesh', mesh_file=self.source) | dict(
            parent=parent, name=name, pos_mm=[20., -10., 30.], size_mm=[40., 30., 20.],
            rot_deg=[10., 20., 30.], mass_g=0., collision=False)

    def tagged(self, **kwargs):
        return shell.decorate_parts([self.part(**kwargs)], self.model, self.data)[0]

    def test_decoration_records_world_origin_in_rotated_parent_coordinates(self):
        original = [self.part(), self.part('jaw_soft'), self.part('ankle_left', '脚 · 长绒 · 金色纤维')]
        before = deepcopy(original)
        tagged = shell.decorate_parts(original, self.model, self.data)
        self.assertEqual(original, before)
        self.assertEqual([p['shell_region'] for p in tagged], ['torso', 'head', 'legs'])
        self.assertEqual([p['shell_layer'] for p in tagged], ['surface', 'surface', 'fur'])
        for source, part in zip(original, tagged):
            ref = part['shell_reference']
            self.assertEqual(ref['pos_mm'], source['pos_mm'])
            self.assertEqual(ref['size_mm'], source['size_mm'])
            bid = self.model.body(part['parent']).id
            rotation = self.data.xmat[bid].reshape(3, 3)
            np.testing.assert_allclose(rotation @ (np.array(ref['origin_mm']) / 1000)
                                       + self.data.xpos[bid], 0., atol=1e-12)
        tagged[0]['shell_reference']['pos_mm'][0] = 123.
        self.assertEqual(original, before)

    def test_absolute_scaling_preserves_other_fields_and_non_shell_parts(self):
        tagged = self.tagged(parent='jaw_soft') | {'mouth_tip_fraction': [0., 0., -.5]}
        untagged = self.part(name='Unrelated accessory') | {'color': '#abcdef'}
        original = [tagged, untagged]
        before = deepcopy(original)
        scaled = shell.scale_parts(original, global_scale=80, head_scale=120)
        ref = tagged['shell_reference']
        np.testing.assert_allclose(scaled[0]['size_mm'], np.array(ref['size_mm']) * .96)
        np.testing.assert_allclose(scaled[0]['pos_mm'], np.array(ref['pos_mm']) * .96
                                   + np.array(ref['origin_mm']) * .2)
        for key in set(tagged) - {'pos_mm', 'size_mm', 'shell_reference'}:
            self.assertEqual(scaled[0][key], tagged[key], key)
        self.assertEqual(scaled[1], untagged)
        self.assertEqual(original, before)
        self.assertEqual(shell.scale_parts(scaled, global_scale=80, head_scale=120), scaled)
        self.assertEqual(shell.scale_parts(scaled), original)

    def test_global_scale_scales_world_positions_but_region_scale_uses_attachment(self):
        tagged = [self.tagged(parent='jaw_soft')]
        scaled = shell.scale_parts(tagged, global_scale=75)
        bid = self.model.body('jaw_soft').id
        rotation = self.data.xmat[bid].reshape(3, 3)
        world = lambda part: self.data.xpos[bid] + rotation @ (np.array(part['pos_mm']) / 1000)
        np.testing.assert_allclose(world(scaled[0]), world(tagged[0]) * .75)
        regional = shell.scale_parts(tagged, head_scale=140)
        np.testing.assert_allclose(regional[0]['pos_mm'], np.array(tagged[0]['pos_mm']) * 1.4)

    def test_redecorating_preserves_original_reference_and_settings(self):
        tagged = shell.decorate_parts([self.part(), self.part('jaw_soft'), self.part('ankle_right')],
                                     self.model, self.data)
        scaled = shell.scale_parts(tagged, global_scale=90, head_scale=110, torso_scale=80, legs_scale=70)
        self.assertEqual(shell.decorate_parts(scaled, self.model, self.data), scaled)
        expected = dict(global_scale=90., head_scale=110., torso_scale=80., legs_scale=70.)
        self.assertEqual(shell.settings_from_parts(scaled), expected)
        self.assertEqual(shell.settings_from_parts([self.part()]), dict.fromkeys(expected, 100.))

    def test_metadata_survives_preset_save_load_without_aliasing(self):
        tagged = shell.scale_parts([self.tagged()], global_scale=80, torso_scale=120)
        path = self.folder / 'preset.json'
        editor.save_preset(path, editor.defaults(), parts=tagged)
        loaded = editor.load_design(path)[2]
        self.assertEqual(loaded[0]['shell_reference'], tagged[0]['shell_reference'])
        self.assertEqual(loaded[0]['shell_region'], 'torso')
        self.assertEqual(loaded[0]['shell_layer'], 'surface')
        validated = parts.validate_parts(tagged)
        validated[0]['shell_reference']['pos_mm'][0] += 100
        self.assertNotEqual(validated[0]['shell_reference'], tagged[0]['shell_reference'])

    def test_invalid_shell_metadata_and_percentages_are_rejected(self):
        part = self.tagged()
        malformed = []
        for key in ('shell_region', 'shell_layer', 'shell_reference'):
            invalid = deepcopy(part)
            del invalid[key]
            malformed.append(invalid)
        malformed.extend(part | change for change in (
            {'shell_region': 'wings'}, {'shell_region': []}, {'shell_layer': 'hair'},
            {'shell_layer': []}, {'shell_reference': None}))
        ref = part['shell_reference']
        for change in ({'pos_mm': [True, 0, 0]}, {'size_mm': [1, 2, float('inf')]},
                       {'origin_mm': [0, float('nan'), 0]}, {'origin_mm': [0, 0]},
                       {'global_scale': False}, {'global_scale': 126}, {'global_scale': 49},
                       {'region_scale': 151}, {'region_scale': float('inf')}, {'extra': 1}):
            malformed.append(part | {'shell_reference': ref | change})
        for invalid in malformed:
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                parts.validate_parts([invalid])
        for key, invalid in (('global_scale', True), ('global_scale', 49), ('global_scale', 126),
                             ('head_scale', float('nan')), ('torso_scale', 151), ('legs_scale', 49)):
            with self.subTest(key=key, invalid=invalid), self.assertRaises(ValueError):
                shell.scale_parts([part], **{key: invalid})

    def test_visual_shell_supports_maximum_proportions_with_bounded_references(self):
        original = self.part() | {'size_mm': [300., 240., 200.]}
        tagged = shell.decorate_parts([original], self.model, self.data)
        resized = shell.scale_parts(tagged, global_scale=125, torso_scale=150)
        self.assertEqual(resized[0]['size_mm'], [562.5, 450., 375.])
        self.assertEqual(parts.validate_parts(resized)[0]['shell_reference']['size_mm'], [300., 240., 200.])
        self.assertEqual(shell.scale_parts(resized), tagged)
        path = self.folder / 'largest-shell.json'
        editor.save_preset(path, editor.defaults(), parts=resized)
        loaded = editor.load_design(path)[2]
        self.assertEqual(loaded[0]['size_mm'], resized[0]['size_mm'])
        self.assertEqual(shell.settings_from_parts(loaded)['global_scale'], 125.)
        tree = miniature()
        parts.add_parts(tree, self.folder / 'large', loaded)
        compiled, _ = compile_xml(tree)
        self.assertEqual(compiled.nu, self.model.nu)
        self.assertAlmostEqual(compiled.body_mass.sum(), self.model.body_mass.sum())

    def test_enlarged_size_limit_cannot_be_used_without_valid_visual_shell_metadata(self):
        tagged = self.tagged()
        too_large = tagged | {'size_mm': [562.500001, 40., 40.]}
        malformed = [too_large, self.part() | {'size_mm': [301., 40., 40.]},
                     tagged | {'mass_g': .1, 'size_mm': [301., 40., 40.]},
                     tagged | {'mass_g': False, 'size_mm': [301., 40., 40.]},
                     tagged | {'collision': True, 'mass_g': 1., 'size_mm': [301., 40., 40.]},
                     tagged | {'kind': 'wing', 'mesh_file': '', 'mass_g': 1., 'size_mm': [301., 40., 40.]}]
        for change in ({'size_mm': [300.000001, 40., 40.]}, {'global_scale': 126},
                       {'region_scale': 151}, {'origin_mm': [True, 0., 0.]}, {'unknown': 1}):
            malformed.append(tagged | {'size_mm': [301., 40., 40.],
                                      'shell_reference': tagged['shell_reference'] | change})
        for key in ('shell_region', 'shell_layer', 'shell_reference'):
            part = deepcopy(tagged) | {'size_mm': [301., 40., 40.]}
            del part[key]
            malformed.append(part)
        for part in malformed:
            with self.subTest(part=part), self.assertRaises(ValueError):
                parts.validate_parts([part])

    def test_actual_shell_preset_supports_all_control_extremes(self):
        preset = Path(__file__).resolve().parents[1] / 'shark_duck_plush_v2/assembly/shark-shell.json'
        if not preset.exists():
            preset = Path(__file__).resolve().parent / 'presets/shark-shell.json'
        _, _, original = editor.load_design(preset)
        model = mujoco.MjModel.from_xml_path(str(SOURCE / 'scene.xml'))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        tagged = shell.decorate_parts(original, model, data)
        self.assertEqual(len(tagged), 24)
        for global_scale in (50., 125.):
            for region_scale in (50., 150.):
                with self.subTest(global_scale=global_scale, region_scale=region_scale):
                    resized = shell.scale_parts(tagged, global_scale=global_scale, head_scale=region_scale,
                                                torso_scale=region_scale, legs_scale=region_scale)
                    self.assertEqual(shell.scale_parts(resized), tagged)
                    for before, after in zip(tagged, resized):
                        np.testing.assert_allclose(after['size_mm'],
                            np.array(before['size_mm']) * global_scale * region_scale / 10000)

    def test_visual_geom_lookup_excludes_collision_and_unrelated_accessories(self):
        tagged = self.tagged()
        untagged = self.part()
        wall = shell.decorate_parts([parts.new_part('shell')], self.model, self.data)[0]
        tree = miniature()
        parts.add_parts(tree, self.folder, [tagged, untagged, wall])
        model, _ = compile_xml(tree)
        info = shell.shell_geom_info(model, [tagged, untagged, wall])
        self.assertEqual(len(info), 6)
        self.assertEqual({item['part_id'] for item in info.values()}, {tagged['id'], wall['id']})
        for gid, item in info.items():
            self.assertIn('_visual', model.geom(gid).name)
            self.assertEqual(item['region'], 'torso')
            self.assertEqual(item['layer'], 'surface')

    def test_robot_regions_follow_head_and_leg_ancestry(self):
        expected = {'trunk_base': 'torso', 'neck': 'head', 'neck_pitch': 'head',
                    'yaw_roll_motion': 'head', 'jaw_soft': 'head', 'yaw2roll': 'legs',
                    'hip_l': 'legs', 'upper_leg_left': 'legs', 'leg': 'legs',
                    'ankle_left': 'legs', 'bearing_roll': 'legs', 'ankle_right': 'legs'}
        for name, region in expected.items():
            self.assertEqual(shell.robot_region(self.model, self.model.body(name).id), region, name)

    def test_bounds_use_transformed_mesh_vertices_and_rotated_primitives(self):
        part = self.part()
        tree = miniature()
        parts.add_parts(tree, self.folder, [part])
        model, data = compile_xml(tree)
        gid = model.geom('editor_part_' + part['id'] + '_visual').id
        bid = model.body('trunk_base').id
        quat = np.array(parts._quaternion(part['rot_deg']))
        matrix = np.zeros(9)
        mujoco.mju_quat2Mat(matrix, quat)
        corners = np.array([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
        corners = corners * np.array(part['size_mm']) / 2000 @ matrix.reshape(3, 3).T
        corners += np.array(part['pos_mm']) / 1000
        corners = corners @ data.xmat[bid].reshape(3, 3).T + data.xpos[bid]
        low, high = shell.bounds_for_geoms(model, data, [gid])
        np.testing.assert_allclose(low, corners.min(axis=0), atol=1e-8)
        np.testing.assert_allclose(high, corners.max(axis=0), atol=1e-8)
        low, high = shell.bounds_for_geoms(model, data, [model.geom('core').id])
        np.testing.assert_allclose(low, [0., .02, .09], atol=1e-8)
        np.testing.assert_allclose(high, [.04, .04, .15], atol=1e-8)
        self.assertEqual(shell.bounds_for_geoms(model, data, []), (None, None))

    def test_scaled_shell_rebuild_preserves_real_robot_geometry_and_actuators(self):
        source = SOURCE / 'robot_groundcontact.xml'
        digest = hashlib.sha256(source.read_bytes()).digest()
        values = editor.defaults()
        before_values = deepcopy(values)
        baseline_path = editor.build_scene(PROJECT, self.folder / 'base', values)
        base = mujoco.MjModel.from_xml_path(str(baseline_path))
        base_data = mujoco.MjData(base)
        mujoco.mj_forward(base, base_data)
        tagged = shell.decorate_parts([self.part(), self.part('jaw_soft'), self.part('ankle_left')], base, base_data)
        resized = shell.scale_parts(tagged, global_scale=75, head_scale=120, torso_scale=90, legs_scale=110)
        path = editor.build_scene(PROJECT, self.folder / 'scaled', values, parts=resized)
        model = mujoco.MjModel.from_xml_path(str(path))
        self.assertEqual((model.nq, model.nv, model.nu), (base.nq, base.nv, base.nu))
        for field in ('qpos0', 'jnt_range', 'actuator_ctrlrange', 'actuator_gainprm', 'actuator_biasprm'):
            np.testing.assert_array_equal(getattr(model, field), getattr(base, field), err_msg=field)
        for bid in range(1, base.nbody):
            name = base.body(bid).name
            other = model.body(name).id
            for field in ('body_pos', 'body_quat', 'body_mass', 'body_inertia'):
                np.testing.assert_array_equal(getattr(model, field)[other], getattr(base, field)[bid], err_msg=name + field)
            base_ids = range(base.body_geomadr[bid], base.body_geomadr[bid] + base.body_geomnum[bid])
            other_ids = range(model.body_geomadr[other], model.body_geomadr[other] + model.body_geomnum[other])
            self.assertEqual(len(base_ids), len(other_ids))
            for gid, other_gid in zip(base_ids, other_ids):
                for field in ('geom_pos', 'geom_quat', 'geom_size', 'geom_contype', 'geom_conaffinity'):
                    np.testing.assert_array_equal(getattr(model, field)[other_gid], getattr(base, field)[gid], err_msg=name + field)
                if base.geom_type[gid] == mujoco.mjtGeom.mjGEOM_MESH:
                    mesh, other_mesh = base.geom_dataid[gid], model.geom_dataid[other_gid]
                    start, other_start = base.mesh_vertadr[mesh], model.mesh_vertadr[other_mesh]
                    count, other_count = base.mesh_vertnum[mesh], model.mesh_vertnum[other_mesh]
                    self.assertEqual(count, other_count)
                    np.testing.assert_array_equal(base.mesh_vert[start:start + count], model.mesh_vert[other_start:other_start + count])
        self.assertEqual(values, before_values)
        self.assertEqual(hashlib.sha256(source.read_bytes()).digest(), digest)


if __name__ == '__main__':
    unittest.main(verbosity=2)
