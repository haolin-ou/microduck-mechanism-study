import contextlib,io,json,tempfile,unittest
from pathlib import Path
import numpy as np
import mujoco
import model
from runtime import EditorSession
from grasp_config import defaults,validate

class GraspTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.folder=Path(self.tmp.name);self.session=EditorSession(Path('D:/Microduck'),self.folder)
        self.addCleanup(self.session.close)

    def apply(self,settings):
        self.assertIn('grasp',__import__('inspect').signature(self.session.apply).parameters,'Grasp integration missing')
        with contextlib.redirect_stdout(io.StringIO()):return self.session.apply(model.defaults(),grasp=settings)

    def test_disabled_preserves_robot_and_enabled_adds_only_payload_mass(self):
        base=self.apply(defaults());mass=base.model.body_mass.sum();size=self.session.summary['size_mm'].copy()
        sim=self.apply(defaults()|{'enabled':True})
        self.assertEqual(sim.model.nu,14)
        self.assertAlmostEqual(sim.model.body_mass.sum()-mass,.02,places=8)
        self.assertAlmostEqual(self.session.summary['mass_g'],mass*1000,places=8)
        np.testing.assert_allclose(self.session.summary['size_mm'],size)
        self.assertFalse(sim.grasp.held)
        self.assertEqual(sim.grasp.mode,'idle')

    def test_pickup_lifts_weighted_object_then_release_and_reset(self):
        sim=self.apply(defaults()|{'enabled':True})
        g=sim.grasp;z=sim.data.xpos[g.object_id,2]
        g.pickup()
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(500):sim.step()
        self.assertTrue(g.held,g.status)
        self.assertEqual(g.mode,'hold')
        self.assertGreater(sim.data.xpos[g.object_id,2],z+.012)
        self.assertGreater(sim.uprightness(),.7)
        g.release();self.assertFalse(g.held)
        old_z=sim.data.xpos[g.object_id,2]
        for _ in range(30):sim.step()
        self.assertLess(sim.data.xpos[g.object_id,2],old_z-.01)
        self.session.reset();self.assertFalse(g.held);self.assertEqual(g.mode,'idle')
        np.testing.assert_allclose(sim.policy.head_offset,0.)

    def test_manual_grip_cannot_teleport_remote_object_and_motion_stays_limited(self):
        sim=self.apply(defaults()|{'enabled':True});g=sim.grasp
        before=sim.data.qpos.copy()
        with self.assertRaises(ValueError):g.grip()
        np.testing.assert_array_equal(sim.data.qpos,before)
        g.configure_motion(defaults()|{'enabled':True,'yaw_deg':40.,'head_deg':-20.,'roll_deg':10.})
        g.manual()
        for _ in range(200):sim.step()
        self.assertGreater(abs(sim.policy.head_offset[2]),.3)
        self.assertLessEqual(np.max(abs(sim.policy.head_offset)),1.4)
        self.assertTrue(np.isfinite(sim.data.qpos).all())

    def test_stable_carry_obeys_requested_speed_and_keeps_orientation(self):
        sim=self.apply(defaults()|{'enabled':True,'walk_speed':.34})
        g=sim.grasp;g.pickup()
        for _ in range(350):sim.step()
        self.assertTrue(g.held)
        errors=[]
        origin=sim.data.qpos[:2].copy()
        for _ in range(300):
            sim.step((.34,0,0))
            self.assertAlmostEqual(sim.policy.vel_cmd[0],.34,places=6)
            actual=sim.data.site_xmat[g.site_id].reshape(3,3)
            errors.append(np.arccos(np.clip((np.trace(g.reference.T@actual)-1)/2,-1,1)))
        self.assertGreater(sim.data.qpos[0]-origin[0],.1)
        self.assertLess(float(np.sqrt(np.mean(np.square(errors)))),.15)
        self.assertGreater(sim.uprightness(),.7)
        self.assertTrue(g.held)

    def test_scaled_support_keeps_payload_and_never_collides_with_robot(self):
        with contextlib.redirect_stdout(io.StringIO()):
            sim=self.session.apply(model.defaults()|{'overall_height_mm':800},grasp=defaults()|{'enabled':True})
        g=sim.grasp;support=sim.model.geom('editor_grasp_support').id
        payload=sim.model.geom('editor_grasp_geom').id
        z=sim.data.xpos[g.object_id,2]
        contacts=0
        for _ in range(100):
            mujoco.mj_step(sim.model,sim.data)
            for c in sim.data.contact:
                if support in (c.geom1,c.geom2):
                    self.assertIn(payload,(c.geom1,c.geom2));contacts+=1
        self.assertGreater(contacts,0)
        self.assertGreater(sim.data.xpos[g.object_id,2],z-.003)
        for i in range(sim.model.ngeom):
            if i in (support,payload):continue
            self.assertFalse((sim.model.geom_contype[i]&sim.model.geom_conaffinity[support]) or
                             (sim.model.geom_contype[support]&sim.model.geom_conaffinity[i]))

    def test_v5_roundtrip_and_v4_default_off(self):
        p=self.folder/'grasp.json';settings=defaults()|{'enabled':True,'mass_g':25.,'yaw_deg':12.5}
        self.assertTrue(hasattr(model,'load_editor_configuration'),'Grasp persistence missing')
        model.save_preset(p,model.defaults(),grasp=settings)
        self.assertEqual(model.load_editor_configuration(p)[4],settings)
        self.assertEqual(len(model.load_configuration(p)),4)
        payload=json.loads(p.read_text(encoding='utf-8'));payload.pop('grasp');payload['schema_version']=4
        p.write_text(json.dumps(payload),encoding='utf-8')
        self.assertEqual(model.load_editor_configuration(p)[4],defaults())

    def test_invalid_settings_are_rejected(self):
        for setting in ({'mass_g':float('nan')},{'size_mm':0},{'enabled':1},{'walk_speed':5},{'mass_g':True}):
            with self.assertRaises(ValueError):validate(setting)

if __name__=='__main__':unittest.main(verbosity=2)
