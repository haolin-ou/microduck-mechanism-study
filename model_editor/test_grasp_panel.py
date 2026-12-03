"""Real Tk tests for the standalone mouth-grasp sidebar."""
import importlib.util
import tkinter as tk
from tkinter import ttk
import unittest

from grasp_config import defaults


class GraspPanelTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('grasp_panel'),
                             'The standalone grasp panel must be implemented.')
        from grasp_panel import GraspPanel
        self.root = tk.Tk()
        self.root.withdraw()
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('.', font=('Microsoft YaHei UI', 10))
        style.configure('Muted.TLabel', font=('Microsoft YaHei UI', 9))
        self.events = []
        self.actions = []
        self.panel = GraspPanel(
            self.root,
            on_change=lambda: self.events.append('change'),
            on_pause=lambda: self.events.append('pause'),
            on_action=self.actions.append,
        )
        self.panel.pack(fill='both', expand=True)

    def tearDown(self):
        if hasattr(self, 'root'):
            self.root.update_idletasks()
            self.root.destroy()

    def test_defaults_and_programmatic_load_do_not_notify(self):
        self.assertEqual(self.panel.get_settings(), defaults())
        loaded = defaults() | {'enabled': True, 'stabilize': False,
                               'mass_g': 23.123456789123, 'neck_deg': -12.123456789,
                               'walk_speed': .123456789123}
        self.panel.set_settings(loaded)
        self.assertEqual(self.panel.get_settings(), loaded)
        self.assertEqual(self.events, [])
        self.assertEqual(self.actions, [])

    def test_numeric_edits_preserve_entered_precision(self):
        self.panel.fields['head_deg'].set('12.123456789123')
        self.panel.fields['move_seconds'].set('2.000000012345')
        values = self.panel.get_settings()
        self.assertEqual(values['head_deg'], 12.123456789123)
        self.assertEqual(values['move_seconds'], 2.000000012345)

    def test_invalid_numeric_input_is_rejected(self):
        for field, value in [('mass_g', ''), ('head_deg', 'not a number'),
                             ('neck_deg', 'NaN'), ('move_seconds', 'inf'),
                             ('size_mm', '100'), ('walk_speed', '-0.1')]:
            with self.subTest(field=field, value=value):
                self.panel.set_settings(defaults())
                self.panel.fields[field].set(value)
                with self.assertRaises(ValueError):
                    self.panel.get_settings()

    def test_invalid_programmatic_load_keeps_previous_values(self):
        previous = self.panel.get_settings()
        with self.assertRaises(ValueError):
            self.panel.set_settings({'mass_g': -1})
        self.assertEqual(self.panel.get_settings(), previous)
        self.assertEqual(self.events, [])

    def test_structure_edits_pause_then_notify(self):
        for variable, value in [(self.panel.enabled, True),
                                (self.panel.fields['mass_g'], '25'),
                                (self.panel.fields['size_mm'], '20')]:
            with self.subTest(value=value):
                self.events.clear()
                variable.set(value)
                self.assertEqual(self.events, ['pause', 'change'])

    def test_action_parameter_edits_do_not_pause_or_notify(self):
        for field, value in {'neck_deg': '-10', 'head_deg': '4', 'yaw_deg': '8',
                              'roll_deg': '2', 'pick_neck_deg': '-35',
                              'move_seconds': '1.5', 'walk_speed': '.08'}.items():
            self.panel.fields[field].set(value)
        self.panel.stabilize.set(False)
        self.assertEqual(self.events, [])
        self.assertEqual(self.actions, [])

    def test_all_action_buttons_dispatch_without_panel_validation(self):
        expected = ['pickup', 'manual', 'grip', 'walk', 'release', 'home']
        self.assertEqual(set(self.panel.buttons), set(expected))
        self.panel.fields['mass_g'].set('')
        self.events.clear()
        for action in expected:
            self.panel.buttons[action].invoke()
        self.assertEqual(self.actions, expected)
        self.assertEqual(self.events, [])

    def test_status_can_be_updated(self):
        self.panel.set_status('已夹住：20 g')
        self.assertEqual(self.panel.status.get(), '已夹住：20 g')

    def test_angle_sliders_update_fields_without_dirtying(self):
        self.panel.scales['neck_deg'].set(-12.3)
        self.root.update_idletasks()
        self.assertAlmostEqual(self.panel.get_settings()['neck_deg'], -12.3)
        self.assertEqual(self.events, [])

    def test_panel_fits_narrow_sidebar_and_keeps_actions_above_angles(self):
        self.root.deiconify()
        self.root.geometry('380x1000')
        self.root.update()
        self.root.update_idletasks()
        self.assertLessEqual(self.panel.winfo_reqwidth(), 380)
        for button in self.panel.buttons.values():
            self.assertLess(button.winfo_rooty(), self.panel.scales['neck_deg'].winfo_rooty())


if __name__ == '__main__':
    unittest.main(verbosity=2)
