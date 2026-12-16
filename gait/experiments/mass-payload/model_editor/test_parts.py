"""Rigid accessories, their inertia, collision shape and imported mesh contracts."""
from copy import deepcopy
import hashlib
from pathlib import Path
import struct
import tempfile
import unittest
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

import model as editor
try:
    import parts
except ModuleNotFoundError:
    parts = None


PROJECT = Path('D:/Microduck')
SOURCE = PROJECT / 'vendor/microduck_rl/src/mjlab_microduck/robot/microduck'
STL_DTYPE = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])


def write_cube(path, size=(2, 3, 4), offset=(10, 20, 30)):
    vertices = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
                         [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], dtype=float)
    vertices = vertices * size + offset
    faces = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
             [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]]
    triangles = np.zeros(len(faces), dtype=STL_DTYPE)
    triangles['vertices'] = vertices[faces]
    path.write_bytes(b'Accessory test cube'.ljust(80, b' ') + struct.pack('<I', len(faces))
                     + triangles.tobytes())


def miniature():
    return ET.fromstring('''<mujoco><compiler angle="radian"/><option gravity="0 0 0"/>
        <asset/><worldbody><body name="trunk_base" pos="0 0 0.5">
        <freejoint/><inertial mass="1" pos="0 0 0" diaginertia="0.01 0.01 0.01"/>
        </body></worldbody></mujoco>''')


def compile_xml(root):
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


class PartsTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(parts, 'parts.py implementation is not available yet')
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.output = Path(self.tmp.name)

    def test_new_parts_have_unique_ids_valid_defaults_and_independent_vectors(self):
        left = parts.new_part('wing')
        right = parts.new_part('wing', side=-1)
        self.assertNotEqual(left['id'], right['id'])
        self.assertEqual(left['pos_mm'][1], -right['pos_mm'][1])
        self.assertEqual(left['size_mm'], [55, 12, 80])
        self.assertTrue(left['collision'])
        normalized = parts.validate_parts([left, right, parts.new_part('shell')])
        normalized[0]['pos_mm'][0] = 100
        self.assertNotEqual(left['pos_mm'][0], 100)
        self.assertEqual(parts.validate_parts(None), [])

    def test_validation_rejects_bad_types_unknown_fields_and_unsafe_ids(self):
        original = parts.new_part('wing')
        changes = [dict(extra=True), dict(id='../bad'), dict(id='A' * 32), dict(kind='ball'),
                   dict(parent='unknown'), dict(name=''), dict(name='x' * 81),
                   dict(pos_mm=[0, 0]), dict(pos_mm=[True, 0, 0]), dict(pos_mm=[301, 0, 0]),
                   dict(rot_deg=[0, 181, 0]), dict(size_mm=[1, 20, 20]),
                   dict(size_mm=[20, float('nan'), 20]), dict(mass_g=float('inf')),
                   dict(mass_g='10'), dict(mass_g=False), dict(collision=1),
                   dict(color='blue'), dict(color='#12345678'), dict(mesh_file=42),
                   dict(thickness_mm=0), dict(kind='shell', thickness_mm=10, size_mm=[20, 40, 40])]
        for change in changes:
            with self.subTest(change=change), self.assertRaises(ValueError):
                parts.validate_parts([original | change])
        missing = deepcopy(original)
        del missing['mass_g']
        for payload in ({}, [missing], [original, original], [parts.new_part('wing') for _ in range(33)]):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                parts.validate_parts(payload)
        for kind in ('ball', None):
            with self.assertRaises(ValueError):
                parts.new_part(kind)

    def test_wing_mass_and_inertia_are_exact_and_add_no_coordinates(self):
        robot = miniature()
        part = parts.new_part('wing') | {'mass_g': 15., 'size_mm': [60, 10, 80]}
        parts.add_parts(robot, self.output, [part], friction=.7)
        result, _ = compile_xml(robot)
        body = result.body('editor_part_' + part['id'])
        self.assertEqual(result.nq, 7)
        self.assertEqual(result.nu, 0)
        self.assertAlmostEqual(result.body_mass.sum(), 1.015)
        np.testing.assert_allclose(np.sort(body.inertia),
                                   np.sort(.015 / 5 * np.array([.005**2 + .04**2,
                                                               .03**2 + .04**2,
                                                               .03**2 + .005**2])))
        geom = result.geom('editor_part_' + part['id'] + '_collision')
        self.assertEqual(geom.contype[0], 1)
        self.assertEqual(geom.conaffinity[0], 1)
        self.assertAlmostEqual(geom.friction[0], .7)

    def test_fixed_accessory_follows_rotated_parent_and_uses_degree_rotation(self):
        part = parts.new_part('wing') | {'pos_mm': [20, 30, 40], 'rot_deg': [0, 0, 90]}
        robot = miniature()
        parts.add_parts(robot, self.output, [part])
        model, data = compile_xml(robot)
        data.qpos[:3] = [1, 2, 3]
        data.qpos[3:7] = [np.sqrt(.5), 0, np.sqrt(.5), 0]
        mujoco.mj_forward(model, data)
        parent = model.body('trunk_base').id
        body = model.body('editor_part_' + part['id']).id
        rotation = data.xmat[parent].reshape(3, 3)
        np.testing.assert_allclose(data.xpos[body], data.xpos[parent] + rotation @ [.02, .03, .04])
        relative = rotation.T @ data.xmat[body].reshape(3, 3)
        np.testing.assert_allclose(relative, [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)
        self.assertEqual(model.body_jntnum[body], 0)

    def test_shell_is_five_nonoverlapping_walls_with_volume_weighted_mass(self):
        robot = miniature()
        part = parts.new_part('shell') | {'pos_mm': [0, 0, 0], 'size_mm': [80, 84, 66],
                                          'thickness_mm': 2, 'mass_g': 20}
        parts.add_parts(robot, self.output, [part])
        body = robot.find('.//body[@name="editor_part_' + part['id'] + '"]')
        walls = [g for g in body.findall('geom') if g.get('group') == '3']
        self.assertEqual(len(walls), 5)
        bounds = []
        volumes = []
        masses = []
        for wall in walls:
            size = np.fromstring(wall.get('size'), sep=' ')
            pos = np.fromstring(wall.get('pos'), sep=' ')
            bounds.append((pos - size, pos + size))
            volumes.append(np.prod(size * 2))
            masses.append(float(wall.get('mass')))
        for index, (low, high) in enumerate(bounds):
            for otherlow, otherhigh in bounds[index + 1:]:
                self.assertLessEqual(np.min(np.minimum(high, otherhigh) - np.maximum(low, otherlow)), 1e-12)
        expected_volume = .08 * .084 * .066 - (.08 - .004) * (.084 - .004) * (.066 - .002)
        self.assertAlmostEqual(sum(volumes), expected_volume)
        np.testing.assert_allclose(np.array(masses) / volumes, .02 / expected_volume)
        model, _ = compile_xml(robot)
        self.assertAlmostEqual(model.body_mass.sum(), 1.02)

    def test_shell_cavity_and_bottom_are_open_but_walls_collide(self):
        robot = miniature()
        part = parts.new_part('shell') | {'pos_mm': [0, 0, 0], 'size_mm': [80, 80, 60]}
        parts.add_parts(robot, self.output, [part])
        probe = ET.SubElement(robot.find('worldbody'), 'body', name='probe', pos='0 0 0.5')
        ET.SubElement(probe, 'freejoint')
        ET.SubElement(probe, 'geom', type='sphere', size='.002', mass='.001')
        model, data = compile_xml(robot)
        self.assertEqual(data.ncon, 0)
        address = model.jnt_qposadr[model.body_jntadr[model.body('probe').id]]
        data.qpos[address:address + 3] = [0, 0, .47]
        mujoco.mj_forward(model, data)
        self.assertEqual(data.ncon, 0)
        data.qpos[address:address + 3] = [.039, 0, .5]
        mujoco.mj_forward(model, data)
        self.assertGreater(data.ncon, 0)

    def test_collision_disabled_preserves_every_gram_and_inertia(self):
        source = self.output / 'cube.stl'
        write_cube(source)
        for kind in ('wing', 'shell', 'mesh'):
            part = parts.new_part(kind, mesh_file=source if kind == 'mesh' else None)
            robot = miniature()
            parts.add_parts(robot, self.output, [part])
            enabled, _ = compile_xml(robot)
            robot = miniature()
            part['collision'] = False
            parts.add_parts(robot, self.output, [part])
            disabled, _ = compile_xml(robot)
            np.testing.assert_allclose(disabled.body_mass, enabled.body_mass)
            np.testing.assert_allclose(disabled.body_inertia, enabled.body_inertia)
            self.assertFalse(disabled.geom_contype.any())
            self.assertFalse(disabled.geom_conaffinity.any())

    def test_imported_stl_is_centered_scaled_copied_and_uses_box_inertia(self):
        source = self.output / '中文文件.stl'
        write_cube(source)
        before = hashlib.sha256(source.read_bytes()).digest()
        part = parts.new_part('mesh', mesh_file=source) | {'size_mm': [20, 30, 40], 'mass_g': 12,
                                                         'pos_mm': [0, 0, 0]}
        robot = miniature()
        parts.add_parts(robot, self.output / 'generated', [part])
        mesh = robot.find('asset/mesh')
        baked = Path(mesh.get('file'))
        self.assertEqual(baked.parent, self.output / 'generated' / 'parts')
        self.assertTrue(baked.name.isascii())
        vertices = np.frombuffer(baked.read_bytes(), dtype=STL_DTYPE, offset=84)['vertices']
        np.testing.assert_allclose(vertices.min(axis=(0, 1)), [-.01, -.015, -.02], atol=1e-8)
        np.testing.assert_allclose(vertices.max(axis=(0, 1)), [.01, .015, .02], atol=1e-8)
        self.assertEqual(before, hashlib.sha256(source.read_bytes()).digest())
        source.unlink()
        model, _ = compile_xml(robot)
        body = model.body('editor_part_' + part['id'])
        self.assertAlmostEqual(model.body_mass.sum(), 1.012)
        np.testing.assert_allclose(np.sort(body.inertia),
                                   np.sort(.012 / 12 * np.array([.03**2 + .04**2,
                                                                 .02**2 + .04**2,
                                                                 .02**2 + .03**2])))
        self.assertEqual(model.geom('editor_part_' + part['id'] + '_collision').type[0],
                         mujoco.mjtGeom.mjGEOM_BOX)

    def test_stl_dimensions_obey_explicit_units(self):
        source = self.output / 'cube.stl'
        write_cube(source, size=(.02, .03, .04), offset=(0, 0, 0))
        np.testing.assert_allclose(parts.stl_size_mm(source), [20, 30, 40], rtol=1e-6)
        np.testing.assert_allclose(parts.stl_size_mm(source, unit='mm'), [.02, .03, .04], rtol=1e-6)
        with self.assertRaises(ValueError):
            parts.stl_size_mm(source, unit='cm')

    def test_malformed_and_degenerate_meshes_are_rejected(self):
        source = self.output / 'bad.stl'
        payloads = [b'', b'solid ascii\nendsolid', b' ' * 80 + struct.pack('<I', 0),
                    b' ' * 80 + struct.pack('<I', 2) + b' ' * 50]
        for payload in payloads:
            source.write_bytes(payload)
            with self.assertRaises(ValueError):
                parts.stl_size_mm(source)
        write_cube(source, size=(2, 3, 0))
        with self.assertRaises(ValueError):
            parts.stl_size_mm(source)
        write_cube(source)
        raw = bytearray(source.read_bytes())
        struct.pack_into('<f', raw, 96, float('nan'))
        source.write_bytes(raw)
        with self.assertRaises(ValueError):
            parts.stl_size_mm(source)
        flat = np.zeros(4, dtype=STL_DTYPE)
        flat['vertices'] = [[0, 0, 0], [2, 0, 2], [0, 3, 3]]
        source.write_bytes(b' '.ljust(80, b' ') + struct.pack('<I', 4) + flat.tobytes())
        with self.assertRaises(ValueError):
            parts.stl_size_mm(source)
        empty_faces = np.zeros(4, dtype=STL_DTYPE)
        for face, point in zip(empty_faces, [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]):
            face['vertices'] = [point, point, point]
        source.write_bytes(b' '.ljust(80, b' ') + struct.pack('<I', 4) + empty_faces.tobytes())
        with self.assertRaises(ValueError):
            parts.stl_size_mm(source)

    def test_missing_parent_and_duplicate_generated_body_fail_without_mutation(self):
        part = parts.new_part('wing') | {'parent': 'jaw_soft'}
        robot = miniature()
        before = ET.tostring(robot)
        with self.assertRaises(ValueError):
            parts.add_parts(robot, self.output, [part])
        self.assertEqual(before, ET.tostring(robot))
        part['parent'] = 'trunk_base'
        parts.add_parts(robot, self.output, [part])
        before = ET.tostring(robot)
        with self.assertRaises(ValueError):
            parts.add_parts(robot, self.output, [part])
        self.assertEqual(before, ET.tostring(robot))

    def test_default_parts_on_original_robot_preserve_controls_sources_and_finite_physics(self):
        originals = [SOURCE / 'scene.xml', SOURCE / 'robot_groundcontact.xml', SOURCE / 'assets/trunk_base.stl']
        hashes = [hashlib.sha256(path.read_bytes()).digest() for path in originals]
        scene = editor.build_scene(PROJECT, self.output, editor.defaults())
        baseline = mujoco.MjModel.from_xml_path(str(scene))
        robot_path = self.output / 'robot.xml'
        robot = ET.parse(robot_path)
        accessories = [parts.new_part('wing'), parts.new_part('wing', side=-1), parts.new_part('shell')]
        parts.add_parts(robot.getroot(), self.output, accessories)
        robot.write(robot_path, encoding='utf-8', xml_declaration=True)
        model = mujoco.MjModel.from_xml_path(str(scene))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        accessory_contacts = [contact for contact in data.contact
                              if any(model.geom(g).name.startswith('editor_part_') for g in contact.geom)]
        self.assertEqual(len(accessory_contacts), 0, 'Default accessories must clear the original hip collision geoms')
        self.assertEqual((model.nq, model.nv, model.nu), (baseline.nq, baseline.nv, baseline.nu))
        self.assertAlmostEqual(model.body_mass.sum() - baseline.body_mass.sum(), .04)
        np.testing.assert_array_equal(model.jnt_qposadr, baseline.jnt_qposadr)
        for _ in range(100):
            mujoco.mj_step(model, data)
        self.assertTrue(np.isfinite(data.qpos).all())
        self.assertTrue(np.isfinite(data.qvel).all())
        self.assertFalse(data.warning.number.any(), data.warning.number)
        self.assertEqual(hashes, [hashlib.sha256(path.read_bytes()).digest() for path in originals])


if __name__ == '__main__':
    unittest.main(verbosity=2)
