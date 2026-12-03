"""Named hardware profiles must drive the real per-joint simulation controls."""
import contextlib
import io
from pathlib import Path
import tempfile
import tkinter as tk
import unittest
import numpy as np
import model
from runtime import EditorSession
from servo_panel import ServoPanel

LABEL18='飞特 SC0018-C001 · 7.4 V'
LABEL17='飞特 SC0017-C001 · 7.4 V'

class FeetechTests(unittest.TestCase):
    def setUp(self):
        self.root=tk.Tk();self.root.withdraw()
        self.addCleanup(self.close_root)
        self.panel=ServoPanel(self.root,lambda:None,lambda:None)
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.folder=Path(self.tmp.name)

    def close_root(self):
        # Drain pending Tk theme events before destroying each test interpreter.
        self.root.update_idletasks()
        self.root.destroy()

    def choose(self,label):
        self.assertIn(label,self.panel.profile_box.cget('values'),'Missing requested Feetech model')
        self.panel.profile.set(label)
        self.panel._profile_changed()

    def test_selection_is_per_joint_and_preset_reopens_model_identity(self):
        self.panel.select_joint('left_knee');self.choose(LABEL18)
        self.panel.select_joint('right_knee');self.choose(LABEL17)
        settings=self.panel.get_servos()
        self.assertEqual(set(settings),{'left_knee','right_knee'})
        self.assertEqual(settings['left_knee'],dict(mass_g=19.5,torque_nm=7.5*.0980665,speed_rpm=70.,kp=200.))
        self.assertEqual(settings['right_knee'],dict(mass_g=17.7,torque_nm=6.2*.0980665,speed_rpm=95.,kp=200.))
        preset=self.folder/'混合飞特.json'
        model.save_preset(preset,model.defaults(),servos=settings)
        self.panel.set_servos(model.load_configuration(preset)[3])
        self.panel.select_joint('left_knee');self.assertEqual(self.panel.profile.get(),LABEL18)
        self.assertIn('13 × 29 × 29.2',self.panel.profile_info.get())
        self.panel.select_joint('right_knee');self.assertEqual(self.panel.profile.get(),LABEL17)
        self.assertIn('12 × 29.8 × 29.6',self.panel.profile_info.get())

    def test_manual_changes_and_copy_all_preserve_existing_workflow(self):
        self.choose(LABEL18)
        self.panel.fields['mass_g'].set('21.25')
        self.assertEqual(self.panel.profile.get(),'自定义参数')
        self.panel.select_joint('right_ankle');self.panel.select_joint('left_hip_yaw')
        self.assertEqual(self.panel.profile.get(),'自定义参数')
        self.assertEqual(self.panel.get_servos()['left_hip_yaw']['mass_g'],21.25)
        self.choose(LABEL17);self.panel.copy_all()
        self.assertEqual(len(self.panel.get_servos()),14)
        self.panel.select_joint('neck_pitch');self.assertEqual(self.panel.profile.get(),LABEL17)
        self.panel.restore_current()
        self.assertNotIn('neck_pitch',self.panel.get_servos())
        self.assertEqual(self.panel.profile.get(),'继承当前模型')

    def test_both_models_reach_specified_torque_speed_and_mass_in_simulation(self):
        session=EditorSession(Path('D:/Microduck'),self.folder/'work')
        self.addCleanup(session.close)
        with contextlib.redirect_stdout(io.StringIO()):
            session.apply(model.defaults())
            baseline=session.summary['mass_g']
            for label,mass,kgcm,rpm in ((LABEL18,19.5,7.5,70.),(LABEL17,17.7,6.2,95.)):
                self.choose(label);self.panel.copy_all()
                sim=session.apply(model.defaults(),servos=self.panel.get_servos())
                self.assertAlmostEqual(session.summary['mass_g'],baseline+14*(mass-18.),places=6)
                np.testing.assert_allclose(sim.model.actuator_forcerange[:,1],kgcm*.0980665)
                act=sim.bam.model.actuator
                volts=act.compute_control(np.full(14,10.),np.zeros(14),np.zeros(14),.005)
                np.testing.assert_allclose(act.compute_torque(volts,True,np.zeros(14),np.zeros(14)),kgcm*.0980665)
                np.testing.assert_allclose(act.compute_torque(volts,True,np.zeros(14),np.full(14,rpm*2*np.pi/60)),0.,atol=1e-12)
                for _ in range(120):sim.step()
                self.assertTrue(np.isfinite(sim.data.qpos).all())

if __name__=='__main__':unittest.main(verbosity=2)
