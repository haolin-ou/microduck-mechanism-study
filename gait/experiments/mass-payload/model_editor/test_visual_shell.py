import unittest,tempfile
from pathlib import Path
import numpy as np
import parts
from test_parts import miniature,compile_xml,write_cube

class VisualShellTests(unittest.TestCase):
    def test_zero_mass_visual_shell_preserves_physics_and_can_be_weighted(self):
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder);source=folder/'cube.stl';write_cube(source)
            part=parts.new_part('mesh',mesh_file=source);part.update(mass_g=0.,collision=False)
            base,data=compile_xml(miniature())
            tree=miniature();parts.add_parts(tree,folder/'build',[part]);model,data=compile_xml(tree)
            self.assertEqual(model.nu,base.nu)
            self.assertAlmostEqual(model.body_mass.sum(),base.body_mass.sum())
            np.testing.assert_allclose(model.body_inertia[1],base.body_inertia[1])
            self.assertEqual(model.geom_contype.sum(),0)
            part['mass_g']=30.;tree=miniature();parts.add_parts(tree,folder/'weighted',[part])
            weighted,_=compile_xml(tree);self.assertAlmostEqual(weighted.body_mass.sum(),1.03)

    def test_head_shell_mouth_anchor_tracks_part_transform(self):
        import xml.etree.ElementTree as ET
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder);source=folder/'beak.stl';write_cube(source)
            part=parts.new_part('mesh',mesh_file=source)
            part.update(parent='jaw_soft',collision=False,mass_g=0.,pos_mm=[10,20,30],size_mm=[40,30,20],rot_deg=[0,0,90],mouth_tip_fraction=[.5,0,0])
            tree=miniature();head=ET.SubElement(tree.find('worldbody/body'),'body',name='jaw_soft')
            ET.SubElement(head,'site',name='mouth_tip',pos='0 0 0')
            try:parts.add_parts(tree,folder/'build',[part])
            except ValueError as exc:self.fail('Head shell mouth anchor missing: '+str(exc))
            tip=tree.find(".//site[@name='mouth_tip']")
            np.testing.assert_allclose(np.fromstring(tip.get('pos'),sep=' '),[.01,.04,.03],atol=1e-10)
            part['parent']='trunk_base'
            with self.assertRaises(ValueError):parts.validate_parts([part])

    def test_visual_shell_combines_with_servo_and_total_mass_controls(self):
        from runtime import EditorSession
        from servos import default_servo
        import model,contextlib,io
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder);source=folder/'shell.stl';write_cube(source)
            part=parts.new_part('mesh',mesh_file=source);part.update(mass_g=0.,collision=False)
            session=EditorSession(Path('D:/Microduck'),folder/'runtime')
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    sim=session.apply(model.defaults()|{'overall_mass_g':900},parts=[part],servos={'left_knee':default_servo()})
                self.assertAlmostEqual(sim.model.body_mass.sum(),.9,places=8)
                self.assertEqual(sim.model.body('editor_part_'+part['id']).mass[0],0.)
            finally:session.close()

    def test_long_beak_can_pickup_after_real_motor_tracking_error(self):
        from runtime import EditorSession
        from grasp_config import defaults
        import model,contextlib,io
        with tempfile.TemporaryDirectory() as folder:
            folder=Path(folder);source=folder/'beak.stl';write_cube(source)
            part=parts.new_part('mesh',mesh_file=source)
            part.update(parent='jaw_soft',collision=False,mass_g=0.,pos_mm=[0,0,-160],size_mm=[25,20,40],mouth_tip_fraction=[0,0,-.5])
            session=EditorSession(Path('D:/Microduck'),folder/'runtime')
            try:
                with contextlib.redirect_stdout(io.StringIO()):sim=session.apply(model.defaults(),parts=[part],grasp=defaults()|{'enabled':True})
                sim.grasp.pickup()
                for _ in range(450):sim.step()
                self.assertTrue(sim.grasp.held,sim.grasp.status)
                self.assertGreater(sim.uprightness(),.7)
            finally:session.close()

    def test_zero_mass_collision_shape_is_rejected(self):
        part=parts.new_part('mesh',mesh_file='example.stl');part['mass_g']=0.
        with self.assertRaises(ValueError):parts.validate_parts([part])
        part=parts.new_part('shell');part.update(mass_g=0.,collision=False)
        with self.assertRaises(ValueError):parts.validate_parts([part])

if __name__=='__main__':unittest.main()
