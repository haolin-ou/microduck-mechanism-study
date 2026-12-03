"""Physics checks for the original-hardware reference robot."""
import hashlib
from pathlib import Path
import unittest
import numpy as np
import mujoco

ROOT = Path('D:/Microduck')
SOURCE = ROOT / 'vendor/microduck_rl/src/mjlab_microduck/robot/microduck/robot_groundcontact.xml'

class InertiaTests(unittest.TestCase):
    def test_parallel_axis_combines_two_bodies(self):
        from build_model import combine_inertias
        mass, center, inertia = combine_inertias([(1., np.zeros(3), np.eye(3)), (1., np.array([1.,0,0]), np.eye(3))])
        self.assertAlmostEqual(mass,2.)
        np.testing.assert_allclose(center,[.5,0,0])
        np.testing.assert_allclose(inertia,np.diag([2.,2.5,2.5]))

class ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from build_model import build
        before=hashlib.sha256(SOURCE.read_bytes()).hexdigest()
        cls.scene=build()
        cls.model=mujoco.MjModel.from_xml_path(str(cls.scene))
        cls.source=mujoco.MjModel.from_xml_path(str(SOURCE.parent/'scene.xml'))
        cls.source_unchanged=before==hashlib.sha256(SOURCE.read_bytes()).hexdigest()
        import json
        cls.parts=json.loads((cls.scene.parent/'parts.json').read_text())

    def test_original_motors_and_limits(self):
        self.assertEqual(self.model.nu,14)
        for i in range(self.source.nu):
            old=self.source.joint(int(self.source.actuator_trnid[i,0]));new=self.model.joint(old.name)
            np.testing.assert_allclose(new.range,old.range)
            np.testing.assert_allclose(new.axis,old.axis)
        self.assertTrue(self.source_unchanged)

    def test_added_mass_is_accounted_exactly(self):
        expected=self.parts['net_added_mass_kg']
        self.assertGreater(self.parts['added_mass_kg'],.01)
        self.assertLess(expected,.3)
        self.assertGreater(self.parts['removed_mass_kg'],.1)
        self.assertEqual(len(self.parts['removed_parts']),11)
        self.assertAlmostEqual(self.model.body_mass.sum()-self.source.body_mass.sum(),expected,places=7)
        for i in range(1,self.model.nbody):
            self.assertTrue(np.all(self.model.body_inertia[i]>0),self.model.body(i).name)

    def test_every_part_has_mass_and_contact_geometry(self):
        for part in self.parts['parts']:
            self.assertGreater(part['mass_kg'],0,part['name'])
            self.assertTrue(part['collision_geoms'],part['name'])
            for name in part['collision_geoms']:
                geom=self.model.geom(name)
                self.assertNotEqual(int(geom.contype[0])|int(geom.conaffinity[0]),0)

    def test_head_contacts_are_thin_surface_patches(self):
        head=next(p for p in self.parts['parts'] if p['name']=='head_shell')
        self.assertGreaterEqual(len(head['collision_geoms']),80)
        for name in head['collision_geoms']:
            mid=int(self.model.geom(name).dataid[0]);start=self.model.mesh_vertadr[mid];count=self.model.mesh_vertnum[mid]
            vertices=self.model.mesh_vert[start:start+count]
            # Long triangles are legitimate on the author's sloping top surface.
            # The proxy must stay a thin shell patch, not fill the head cavity.
            deviation=np.linalg.svd(vertices-vertices.mean(0),compute_uv=False)[-1]/np.sqrt(len(vertices))
            self.assertLess(float(deviation),.002)

    def test_passive_loop_does_not_add_a_motor(self):
        joint=self.model.joint('ref_loop_hinge')
        self.assertTrue(joint.limited[0])
        self.assertEqual(self.model.nu,14)
        self.assertEqual(self.model.nq,self.source.nq+1)

if __name__=='__main__':unittest.main()
