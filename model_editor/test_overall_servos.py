"""Behavioral coverage of aggregate and per-joint physical controls."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
import tkinter as tk
import model
from runtime import EditorSession

PROJECT = Path('D:/Microduck')

class OverallServoTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)
        self.session = EditorSession(PROJECT, self.folder/'work')
        self.addCleanup(self.session.close)

    def require_feature(self):
        self.assertIn('overall_height_mm', model.defaults(), '整体参数尚未加入')
        self.assertTrue(hasattr(model, 'load_configuration'), '舵机方案尚未加入')

    def apply(self, values=None, servos=None):
        with contextlib.redirect_stdout(io.StringIO()):
            return self.session.apply(model.defaults() if values is None else values, servos=servos)

    def test_height_and_weight_reach_targets_without_changing_joint_count(self):
        self.require_feature()
        baseline = self.apply()
        dims = self.session.summary['size_mm'].copy()
        sim = self.apply(model.defaults() | {'overall_height_mm': 320., 'overall_mass_g': 950.})
        self.assertEqual(sim.model.nu, 14)
        self.assertAlmostEqual(sim.model.body_mass.sum()*1000, 950., places=6)
        np.testing.assert_allclose(self.session.summary['size_mm']/dims, 320./dims[2], rtol=2e-5)
        self.assertAlmostEqual(self.session.summary['size_mm'][2], 320., places=3)
        self.assertAlmostEqual(min(self.session.foot_clearances()), .003, places=6)
        for _ in range(15): sim.step()
        self.assertTrue(np.isfinite(sim.data.qpos).all())
        again=self.apply()
        np.testing.assert_allclose(again.model.body_mass, baseline.model.body_mass, atol=1e-12)

    def test_one_servo_changes_only_its_motor_and_mount_mass(self):
        self.require_feature()
        from servos import default_servo
        baseline = self.apply()
        old_mass=baseline.model.body_mass.copy()
        old_limits=baseline.model.actuator_forcerange.copy()
        setting=default_servo() | {'mass_g': 30., 'torque_nm': .4, 'speed_rpm': 90., 'kp': 150.}
        sim=self.apply(servos={'left_knee':setting})
        self.assertAlmostEqual(sim.model.body_mass.sum()-old_mass.sum(), .012, places=9)
        changed=np.flatnonzero(abs(sim.model.body_mass-old_mass)>1e-12)
        self.assertEqual(changed.tolist(), [sim.model.body('upper_leg_left').id])
        idx=sim.model.actuator('left_knee').id
        self.assertAlmostEqual(sim.model.actuator_forcerange[idx,1], .4)
        keep=np.arange(sim.model.nu)!=idx
        np.testing.assert_allclose(sim.model.actuator_forcerange[keep],old_limits[keep])
        act=sim.bam.model.actuator
        volts=act.compute_control(np.ones(14)*10,np.zeros(14),np.zeros(14),.005)
        torque=act.compute_torque(volts,True,np.zeros(14),np.zeros(14))
        self.assertAlmostEqual(torque[idx],.4,places=8)
        np.testing.assert_allclose(torque[keep],old_limits[keep,1])
        speed=np.ones(14)*90.*2*np.pi/60
        self.assertAlmostEqual(act.compute_torque(volts,True,np.zeros(14),speed)[idx],0,places=8)
        for _ in range(20): sim.step()
        self.assertTrue(np.isfinite(sim.data.qpos).all())
        self.session.reset()
        self.assertAlmostEqual(sim.model.actuator_forcerange[idx,1],.4)

    def test_total_mass_keeps_custom_motor_mass_and_rejects_impossible_target(self):
        self.require_feature()
        from servos import default_servo
        servos={'left_knee':default_servo()|{'mass_g':45.}}
        sim=self.apply(model.defaults()|{'overall_mass_g':850.},servos)
        self.assertAlmostEqual(sim.model.body_mass.sum()*1000,850.,places=6)
        self.assertEqual(self.session.summary['servo_mass_g']['left_knee'],45.)
        with self.assertRaises(ValueError):
            self.apply(model.defaults()|{'overall_mass_g':100.},servos)
        self.assertIs(self.session.sim,sim)
        self.assertEqual(self.session.servos,servos)

    def test_v4_preset_and_legacy_defaults(self):
        self.require_feature()
        from servos import default_servo
        servos={'right_ankle':default_servo()|{'mass_g':22.123456789,'torque_nm':.6}}
        values=model.defaults()|{'overall_height_mm':300.}
        p=self.folder/'舵机.json'
        model.save_preset(p,values,servos=servos)
        self.assertEqual(model.load_configuration(p),(values,{},[],servos))
        payload=json.loads(p.read_text(encoding='utf8'))
        self.assertEqual(payload['schema_version'],5)
        payload['schema_version']=3
        payload.pop('servos')
        payload['parameters'].pop('overall_height_mm')
        payload['parameters'].pop('overall_mass_g')
        p.write_text(json.dumps(payload),encoding='utf8')
        restored=model.load_configuration(p)
        self.assertEqual(restored[0]['overall_height_mm'],0.)
        self.assertEqual(restored[3],{})
        with self.assertRaises(ValueError): model.save_preset(p,values,servos={'unknown':default_servo()})
        with self.assertRaises(ValueError): model.save_preset(p,values,servos={'left_knee':default_servo()|{'torque_nm':float('nan')}})

    def test_export_with_accessories_and_unicode_reopens_all_parameters(self):
        self.require_feature()
        from servos import default_servo
        from test_assembly import wing
        from overall import compile_trees
        import xml.etree.ElementTree as ET
        values=model.defaults()|{'overall_height_mm':310.,'overall_mass_g':900.}
        servos={'neck_pitch':default_servo()|{'mass_g':25.,'torque_nm':.7}}
        output=self.folder/'中文导出'
        scene=model.build_scene(PROJECT,output,values,parts=[wing()],servos=servos)
        compiled=compile_trees(ET.parse(output/'robot.xml').getroot(),ET.parse(scene).getroot())
        self.assertAlmostEqual(compiled.body_mass.sum()*1000,900.,places=6)
        preset=output/'parameters.json'
        model.save_preset(preset,values,parts=[wing()],servos=servos)
        restored=model.load_configuration(preset)
        with contextlib.redirect_stdout(io.StringIO()):
            sim=self.session.apply(restored[0],colors=restored[1],parts=restored[2],servos=restored[3])
        self.assertAlmostEqual(self.session.summary['size_mm'][2],310.,places=3)
        self.assertAlmostEqual(sim.model.actuator_forcerange[sim.model.actuator('neck_pitch').id,1],.7)
        self.assertEqual(len(self.session.parts),1)

    def test_mass_targets_and_uniform_height_extremes_remain_physical(self):
        self.require_feature()
        for height in (100.,800.):
            sim=self.apply(model.defaults()|{'overall_height_mm':height})
            self.assertAlmostEqual(self.session.summary['size_mm'][2],height,places=3)
            self.assertTrue(np.all(sim.model.body_mass[1:]>0))
            self.assertTrue(np.all(sim.model.body_inertia[1:]>0))
        for height in (1.,99.,float('nan')):
            with self.assertRaises(ValueError):self.apply(model.defaults()|{'overall_height_mm':height})

    def test_performance_only_edit_accepts_inherited_mass_at_both_height_bounds(self):
        from editor import EditorApp
        root=tk.Tk();root.withdraw()
        with contextlib.redirect_stdout(io.StringIO()):
            app=EditorApp(root,PROJECT,self.folder/'bounds-ui',start_loop=False)
            try:
                for height in (100.,800.):
                    app.restore_defaults()
                    app.fields['overall_height_mm'].set(str(height))
                    self.assertTrue(app.apply())
                    mass=app.session.summary['servo_mass_g']['left_knee']
                    total=app.session.summary['mass_g']
                    panel=app.servo_panel
                    panel.select_joint('left_knee')
                    panel.fields['torque_nm'].set('.5')
                    self.assertEqual(panel.get_servos()['left_knee']['mass_g'],mass)
                    self.assertTrue(app.apply())
                    self.assertAlmostEqual(app.session.summary['mass_g'],total,places=6)
                    self.assertAlmostEqual(app.session.sim.model.actuator_forcerange[3,1],.5)
            finally:app.close()

    def test_widget_selection_preserves_precision_invalid_edits_and_copy(self):
        from servo_panel import ServoPanel
        from servos import default_servo
        root=tk.Tk();root.withdraw()
        try:
            setting=default_servo()|{'mass_g':23.1234567890123}
            panel=ServoPanel(root,lambda:None,lambda:None,{'left_knee':setting})
            panel.select_joint('left_knee')
            panel.fields['kp'].set('180')
            panel.select_joint('right_knee')
            self.assertEqual(panel.get_servos()['left_knee']['mass_g'],setting['mass_g'])
            panel.fields['torque_nm'].set('bad')
            panel.select_joint('left_knee')
            with self.assertRaises(ValueError):panel.get_servos()
            panel.select_joint('right_knee')
            self.assertEqual(panel.fields['torque_nm'].get(),'bad')
            panel.restore_current()
            panel.select_joint('left_knee');panel.copy_all()
            self.assertEqual(len(panel.get_servos()),14)
            self.assertEqual(panel.get_servos()['right_ankle']['mass_g'],setting['mass_g'])
        finally:root.destroy()

    def test_each_of_14_servo_bindings_maps_independently(self):
        self.require_feature()
        from servos import JOINTS,default_servo
        base=self.apply()
        mass=base.model.body_mass.sum()
        settings={name:default_servo()|{'mass_g':19.+i,'torque_nm':.3+i*.05,'speed_rpm':50.+i*5}
                  for i,(name,_,_) in enumerate(JOINTS)}
        sim=self.apply(servos=settings)
        self.assertAlmostEqual(sim.model.body_mass.sum()-mass,sum(x['mass_g']-18 for x in settings.values())/1000,places=9)
        act=sim.bam.model.actuator
        volts=act.compute_control(np.ones(14)*10,np.zeros(14),np.zeros(14),.005)
        torque=act.compute_torque(volts,True,np.zeros(14),np.zeros(14))
        for name,setting in settings.items():
            idx=sim.model.actuator(name).id
            self.assertAlmostEqual(torque[idx],setting['torque_nm'],places=8)
        for _ in range(60):sim.step()
        self.assertTrue(np.isfinite(sim.data.qpos).all())

    def test_widget_individual_selection_save_load_and_restore(self):
        self.require_feature()
        from editor import EditorApp
        root=tk.Tk();root.withdraw()
        with contextlib.redirect_stdout(io.StringIO()):
            app=EditorApp(root,PROJECT,self.folder/'ui',start_loop=False)
            try:
                panel=app.servo_panel
                panel.select_joint('left_knee')
                panel.fields['mass_g'].set('27.125')
                panel.fields['torque_nm'].set('.5')
                panel.select_joint('right_knee')
                self.assertNotIn('right_knee',panel.get_servos())
                self.assertEqual(panel.get_servos()['left_knee']['mass_g'],27.125)
                self.assertTrue(app.apply())
                self.assertEqual(app.session.servos['left_knee']['torque_nm'],.5)
                p=self.folder/'ui.json'
                with patch('editor.filedialog.asksaveasfilename',return_value=str(p)):app.save()
                app.restore_defaults()
                self.assertEqual(app.session.servos,{})
                with patch('editor.filedialog.askopenfilename',return_value=str(p)):app.load()
                self.assertEqual(app.session.servos['left_knee']['mass_g'],27.125)
                self.assertIn('整体',app.detail.get())
                self.assertGreater(app.render_frame().std(),10)
            finally:app.close()

if __name__=='__main__':unittest.main(verbosity=2)
