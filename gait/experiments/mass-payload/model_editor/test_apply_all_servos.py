"""Exercise the real one-click button and the active simulation it replaces."""
import contextlib
import io
from pathlib import Path
import tempfile
import tkinter as tk
import unittest
from unittest.mock import patch
import numpy as np
from editor import EditorApp
from servo_catalog import CATALOG,profile_parameters
from servos import JOINTS

class ApplyAllServoTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=tk.Tk();self.root.withdraw()
        with contextlib.redirect_stdout(io.StringIO()):
            self.app=EditorApp(self.root,Path('D:/Microduck'),Path(self.tmp.name),start_loop=False)
        self.addCleanup(self.app.close)
        self.panel=self.app.servo_panel

    def click_all(self):
        self.assertTrue(hasattr(self.panel,'apply_all_button'),'One-click apply-all button is missing')
        with contextlib.redirect_stdout(io.StringIO()):self.panel.apply_all_button.invoke()

    def test_one_click_applies_named_and_custom_parameters_to_active_simulation(self):
        for label in CATALOG:
            self.panel.select_joint('left_knee')
            self.panel.profile.set(label);self.panel._profile_changed()
            self.click_all()
            expected=profile_parameters(label)
            self.assertEqual(self.app.session.servos,{name:expected for name,_,_ in JOINTS})
            np.testing.assert_allclose(self.app.session.sim.model.actuator_forcerange[:,1],expected['torque_nm'])
            self.assertFalse(self.app.dirty)
            self.assertFalse(self.app.running)
            self.assertEqual(self.app.session.sim.data.time,0.)
        self.panel.fields['mass_g'].set('22.123456789')
        self.panel.fields['torque_nm'].set('.45')
        self.click_all()
        self.assertTrue(all(x['mass_g']==22.123456789 and x['torque_nm']==.45 for x in self.app.session.servos.values()))
        self.assertFalse(self.app.dirty)

    def test_invalid_current_value_does_not_copy_or_replace_active_simulation(self):
        self.panel.select_joint('left_knee');self.panel.fields['mass_g'].set('20')
        self.panel.select_joint('right_knee');self.panel.fields['torque_nm'].set('bad')
        before={name:values.copy() for name,values in self.panel._raw.items()}
        sim=self.app.session.sim
        with patch('servo_panel.messagebox.showerror') as error:self.click_all()
        error.assert_called_once()
        self.assertEqual(self.panel._raw,before)
        self.assertIs(self.app.session.sim,sim)
        self.assertEqual(self.app.session.servos,{})
        self.assertTrue(self.app.dirty)

    def test_failed_total_mass_target_keeps_last_applied_simulation(self):
        label=next(iter(CATALOG))
        self.panel.profile.set(label);self.panel._profile_changed()
        self.app.fields['overall_mass_g'].set('100')
        sim=self.app.session.sim
        with patch('editor.messagebox.showerror') as error:self.click_all()
        error.assert_called_once()
        self.assertIs(self.app.session.sim,sim)
        self.assertEqual(self.app.session.servos,{})
        self.assertEqual(len(self.panel.get_servos()),14)
        self.assertTrue(self.app.dirty)
        self.assertIn('失败',self.app.state.get())

if __name__=='__main__':unittest.main(verbosity=2)
