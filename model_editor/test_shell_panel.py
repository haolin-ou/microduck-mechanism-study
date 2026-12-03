"""Real Tk tests for the independent shell inspection sidebar."""
import importlib.util
import tkinter as tk
from tkinter import ttk
import unittest


DEFAULTS = {
    'enabled': True, 'mode': '半透明', 'region': '全身',
    'show_robot': True, 'show_fur': False, 'opacity': .25,
    'global_scale': 100., 'head_scale': 100.,
    'torso_scale': 100., 'legs_scale': 100.,
}


class ShellPanelTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('shell_panel'),
                             'The standalone shell panel must be implemented.')
        from shell_panel import ShellPanel
        self.root = tk.Tk()
        self.root.withdraw()
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('.', font=('Microsoft YaHei UI', 10))
        style.configure('Muted.TLabel', font=('Microsoft YaHei UI', 9))
        self.views = []
        self.actions = []
        self.panel = ShellPanel(self.root, on_view=lambda: self.views.append('view'),
                                on_action=self.actions.append)
        self.panel.pack(fill='both', expand=True)

    def tearDown(self):
        if hasattr(self, 'root'):
            self.root.update_idletasks()
            self.root.destroy()

    def test_defaults_and_loading_preserve_precision_without_callbacks(self):
        self.assertEqual(self.panel.get_settings(), DEFAULTS)
        loaded = DEFAULTS | {'enabled': False, 'mode': '实色', 'region': '头部',
                             'show_robot': False, 'show_fur': True,
                             'opacity': .2345678912345, 'global_scale': 91.234567891234,
                             'head_scale': 105.12345678912}
        self.panel.set_settings(loaded)
        self.assertEqual(self.panel.get_settings(), loaded)
        self.assertEqual(self.views, [])
        self.assertEqual(self.actions, [])

    def test_each_view_edit_notifies_without_dispatching_geometry_actions(self):
        for variable, value in ((self.panel.enabled, False),
                                (self.panel.show_robot, False),
                                (self.panel.show_fur, True),
                                (self.panel.fields['mode'], '实色'),
                                (self.panel.fields['region'], '腿部'),
                                (self.panel.fields['opacity'], '.4')):
            with self.subTest(value=value):
                self.views.clear()
                variable.set(value)
                self.assertEqual(self.views, ['view'])
                self.assertEqual(self.actions, [])

    def test_geometry_edits_remain_pending_until_action(self):
        for key in ('global_scale', 'head_scale', 'torso_scale', 'legs_scale'):
            self.panel.fields[key].set('99.123456789123')
            self.assertEqual(self.panel.get_settings()[key], 99.123456789123)
        self.assertEqual(self.views, [])
        self.assertEqual(self.actions, [])

    def test_invalid_numeric_edits_are_rejected(self):
        for key, value in (('opacity', ''), ('opacity', 'NaN'), ('opacity', '.01'),
                           ('opacity', '.91'), ('global_scale', 'inf'),
                           ('global_scale', '49.9'), ('global_scale', '125.1'),
                           ('head_scale', '150.1'), ('torso_scale', '-1'),
                           ('legs_scale', 'not a number')):
            with self.subTest(key=key, value=value):
                self.panel.set_settings(DEFAULTS)
                self.panel.fields[key].set(value)
                with self.assertRaises(ValueError):
                    self.panel.get_settings()

    def test_invalid_programmatic_load_does_not_mutate_or_notify(self):
        previous = DEFAULTS | {'region': '腿部', 'global_scale': 88.123456789}
        self.panel.set_settings(previous)
        for invalid in ({'opacity': float('nan')}, {'global_scale': 126},
                        {'head_scale': True}, {'enabled': 'false'},
                        {'mode': '线框'}, {'region': '未知'}, {'unknown': 1}, []):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):
                    self.panel.set_settings(invalid)
                self.assertEqual(self.panel.get_settings(), previous)
        self.assertEqual(self.views, [])
        self.assertEqual(self.actions, [])

    def test_actions_dispatch_once_even_with_unfinished_geometry_input(self):
        expected = ['check', 'scan', 'save_report', 'worst', 'live', 'scale', 'fit27', 'restore']
        self.assertEqual(set(self.panel.buttons), set(expected))
        self.panel.fields['global_scale'].set('')
        for action in expected:
            self.panel.buttons[action].invoke()
        self.assertEqual(self.actions, expected)
        self.assertEqual(self.views, [])

    def test_busy_blocks_actions_and_recovers_without_changing_settings(self):
        previous = self.panel.get_settings()
        self.panel.set_busy(True)
        for button in self.panel.buttons.values():
            self.assertTrue(button.instate(['disabled']))
            button.invoke()
        self.assertEqual(self.actions, [])
        self.panel.set_busy(False)
        for button in self.panel.buttons.values():
            self.assertFalse(button.instate(['disabled']))
        self.panel.buttons['check'].invoke()
        self.assertEqual(self.actions, ['check'])
        self.assertEqual(self.panel.get_settings(), previous)
        self.assertEqual(self.views, [])

    def test_scan_poses_load_silently_and_user_selection_dispatches_pose(self):
        self.assertTrue(hasattr(self.panel, 'set_poses'))
        names = [f'姿态 {number + 1}' for number in range(18)]
        self.panel.set_poses(names)
        self.assertEqual(tuple(self.panel.poses.cget('values')), tuple(names))
        self.assertEqual(self.panel.pose.get(), names[0])
        self.assertTrue(self.panel.poses.instate(['readonly']))
        self.assertEqual(self.panel.get_settings(), DEFAULTS)
        self.assertEqual(self.actions, [])
        self.assertEqual(self.views, [])
        self.panel.poses.current(3)
        self.panel.poses.event_generate('<<ComboboxSelected>>')
        self.assertEqual(self.panel.pose.get(), names[3])
        self.assertEqual(self.actions, ['pose'])
        self.assertEqual(self.views, [])
        self.panel.set_busy(True)
        self.assertTrue(self.panel.poses.instate(['disabled']))
        self.panel.set_busy(False)
        self.assertTrue(self.panel.poses.instate(['readonly', '!disabled']))
        self.panel.set_poses([])
        self.assertEqual(self.panel.pose.get(), '')
        self.assertEqual(tuple(self.panel.poses.cget('values')), ())
        self.assertEqual(self.actions, ['pose'])
        self.assertEqual(self.panel.get_settings(), DEFAULTS)

    def test_status_and_readonly_report_are_replaceable(self):
        self.panel.set_status('检测完成：2 处相交')
        self.panel.set_report('头部 / 颈部：相交\n左腿 / 外壳：相交')
        self.assertEqual(self.panel.status.get(), '检测完成：2 处相交')
        self.assertEqual(self.panel.report.get('1.0', 'end-1c'),
                         '头部 / 颈部：相交\n左腿 / 外壳：相交')
        self.assertEqual(str(self.panel.report.cget('state')), 'disabled')
        self.panel.report.insert('end', '不可写入')
        self.assertNotIn('不可写入', self.panel.report.get('1.0', 'end'))
        self.panel.set_report('尚未检查')
        self.assertEqual(self.panel.report.get('1.0', 'end-1c'), '尚未检查')

    def test_narrow_sidebar_keeps_inspection_before_report_and_scaling(self):
        self.root.deiconify()
        self.root.geometry('364x900')
        self.root.update()
        self.assertLessEqual(self.panel.winfo_reqwidth(), 364)
        for action in ('check', 'scan'):
            button = self.panel.buttons[action]
            self.assertLess(button.winfo_rooty(), self.panel.report.winfo_rooty())
            self.assertLess(button.winfo_rooty() - self.panel.winfo_rooty(), 260)
        self.assertLess(self.panel.report.winfo_rooty(),
                        self.panel.entries['global_scale'].winfo_rooty())
        for key in ('head_scale', 'torso_scale', 'legs_scale'):
            self.assertGreater(self.panel.entries[key].winfo_rooty(),
                               self.panel.entries['global_scale'].winfo_rooty())


if __name__ == '__main__':
    unittest.main(verbosity=2)
