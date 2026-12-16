"""Independent Tk controls for viewing, resizing, and inspecting the outer shell."""
from collections.abc import Mapping
import math
from numbers import Real
import tkinter as tk
from tkinter import ttk


LIMITS = {
    'opacity': (.05, .9),
    'global_scale': (50., 125.),
    'head_scale': (50., 150.),
    'torso_scale': (50., 150.),
    'legs_scale': (50., 150.),
}
MODES = ('实色', '半透明')
REGIONS = ('全身', '腿部', '上半身', '头部')
VIEW_FIELDS = frozenset(('enabled', 'mode', 'region', 'show_robot', 'show_fur', 'opacity'))


def defaults():
    return dict(enabled=True, mode='半透明', region='全身', show_robot=True,
                show_fur=False, opacity=.25, global_scale=100., head_scale=100.,
                torso_scale=100., legs_scale=100.)


def validate(settings=None):
    """Validate a partial settings mapping before any Tk variables are changed."""
    result = defaults()
    if settings is not None:
        if not isinstance(settings, Mapping):
            raise ValueError('外壳设置必须是参数对象。')
        if set(settings) - set(result):
            raise ValueError('外壳设置包含未知参数。')
        result.update(settings)
    for key in ('enabled', 'show_robot', 'show_fur'):
        if not isinstance(result[key], bool):
            raise ValueError(f'{key} 必须是开关值。')
    for key, choices in (('mode', MODES), ('region', REGIONS)):
        if result[key] not in choices:
            raise ValueError(f'{key} 不是支持的外壳显示选项。')
    for key, (low, high) in LIMITS.items():
        value = result[key]
        if (isinstance(value, bool) or not isinstance(value, Real)
                or not math.isfinite(value) or not low <= value <= high):
            raise ValueError(f'{key} 须在 {low:g}～{high:g} 范围内。')
        result[key] = float(value)
    return result


class ShellPanel(ttk.Frame):
    """Dispatch view edits immediately; geometry changes require an action button."""

    def __init__(self, parent, on_view, on_action, settings=None):
        super().__init__(parent, style='Card.TFrame', padding=12)
        self.on_view = on_view
        self.on_action = on_action
        self._loading = True
        self.enabled = tk.BooleanVar(self)
        self.show_robot = tk.BooleanVar(self)
        self.show_fur = tk.BooleanVar(self)
        self.fields = {key: tk.StringVar(self) for key in (*LIMITS, 'mode', 'region')}
        self.mode = self.fields['mode']
        self.region = self.fields['region']
        self.pose = tk.StringVar(self)
        self.status = tk.StringVar(self, '请选择检查当前姿态或扫描动作。')
        self.entries = {}
        self.buttons = {}
        self._opacity_value = tk.DoubleVar(self)

        ttk.Checkbutton(self, text='显示外壳（有 / 没有）',
                        variable=self.enabled).pack(anchor='w')
        visibility = ttk.Frame(self, style='Card.TFrame')
        visibility.pack(fill='x', pady=(5, 8))
        ttk.Checkbutton(visibility, text='原型机', variable=self.show_robot).pack(side='left')
        ttk.Checkbutton(visibility, text='毛发（检查时建议关闭）',
                        variable=self.show_fur).pack(side='left', padx=(10, 0))

        view = ttk.Frame(self, style='Card.TFrame')
        view.pack(fill='x', pady=(0, 7))
        ttk.Label(view, text='区域', style='Card.TLabel').pack(side='left')
        self.region_choice = ttk.Combobox(view, textvariable=self.region, values=REGIONS,
                                          state='readonly', width=7)
        self.region_choice.pack(side='left', padx=(6, 12))
        ttk.Label(view, text='显示', style='Card.TLabel').pack(side='left')
        self.mode_choice = ttk.Combobox(view, textvariable=self.mode, values=MODES,
                                        state='readonly', width=7)
        self.mode_choice.pack(side='left', padx=(6, 0))

        opacity = ttk.Frame(self, style='Card.TFrame')
        opacity.pack(fill='x', pady=(0, 8))
        ttk.Label(opacity, text='不透明度', style='Card.TLabel').pack(side='left')
        self.entries['opacity'] = ttk.Entry(opacity, textvariable=self.fields['opacity'],
                                            width=6, justify='right')
        self.entries['opacity'].pack(side='right', padx=(8, 0))
        self.opacity_scale = ttk.Scale(opacity, from_=.05, to=.9,
                                        variable=self._opacity_value, command=self._slide_opacity)
        self.opacity_scale.pack(side='right', fill='x', expand=True, padx=(10, 0))

        self._action_row((('check', '检查当前姿态'), ('scan', '扫描动作')), primary=True)
        self._hint('网格检测独立于仿真碰撞开关；红色为相交。'
                   '未报出不代表连续运动全程无干涉。', pady=(7, 6))
        ttk.Label(self, textvariable=self.status, style='Muted.TLabel',
                  wraplength=340, justify='left').pack(anchor='w', pady=(0, 7))

        report_frame = ttk.Frame(self, style='Card.TFrame')
        report_frame.pack(fill='x')
        scrollbar = ttk.Scrollbar(report_frame, orient='vertical')
        scrollbar.pack(side='right', fill='y')
        self.report = tk.Text(report_frame, height=8, width=1, wrap='word',
                              font=('Microsoft YaHei UI', 9), relief='solid', borderwidth=1,
                              padx=5, pady=4, state='disabled',
                              yscrollcommand=scrollbar.set)
        self.report.pack(side='left', fill='x', expand=True)
        scrollbar.configure(command=self.report.yview)
        self.set_report('尚未检查。检测结果将显示在这里。')
        pose_row = ttk.Frame(self, style='Card.TFrame')
        pose_row.pack(fill='x', pady=(8, 4))
        ttk.Label(pose_row, text='检查姿态', style='Card.TLabel').pack(side='left')
        self.poses = ttk.Combobox(pose_row, textvariable=self.pose,
                                  state='readonly', width=1)
        self.poses.pack(side='left', fill='x', expand=True, padx=(8, 0))
        self.poses.bind('<<ComboboxSelected>>', lambda _event: self.on_action('pose'))
        self._action_row((('worst', '查看最严重姿态'), ('live', '返回当前姿态')))
        self._button(self, 'save_report', '保存检查报告').pack(fill='x', pady=(7, 0))

        ttk.Separator(self).pack(fill='x', pady=11)
        ttk.Label(self, text='只缩放外壳；原型机尺寸保持不变。',
                  style='Card.TLabel', wraplength=340, justify='left').pack(anchor='w')
        self._number_row('global_scale', '整体比例')
        self._action_row((('scale', '应用缩放'), ('fit27', '适配 27 cm'), ('restore', '还原外壳')))
        self._hint('比例相对于外壳原始尺寸；编辑后点击“应用缩放”。', pady=(7, 6))
        for key, label in (('head_scale', '头部比例'), ('torso_scale', '上半身比例'),
                           ('legs_scale', '腿部比例')):
            self._number_row(key, label)

        for key in ('enabled', 'show_robot', 'show_fur'):
            getattr(self, key).trace_add('write', lambda *_, field=key: self._edited(field))
        for key, variable in self.fields.items():
            variable.trace_add('write', lambda *_, field=key: self._edited(field))
        self.set_settings(settings)

    def _hint(self, text, pady=0):
        ttk.Label(self, text=text, style='Muted.TLabel', wraplength=340,
                  justify='left').pack(anchor='w', pady=pady)

    def _button(self, parent, action, label, primary=False):
        button = ttk.Button(parent, text=label, command=lambda: self.on_action(action),
                            style='Primary.TButton' if primary else 'TButton')
        self.buttons[action] = button
        return button

    def _action_row(self, actions, primary=False):
        row = ttk.Frame(self, style='Card.TFrame')
        row.pack(fill='x', pady=3)
        for column, (action, label) in enumerate(actions):
            row.columnconfigure(column, weight=1, uniform='action')
            self._button(row, action, label, primary).grid(
                row=0, column=column, sticky='ew', padx=(0 if column == 0 else 4, 0))

    def _number_row(self, key, label):
        row = ttk.Frame(self, style='Card.TFrame')
        row.pack(fill='x', pady=4)
        ttk.Label(row, text=label, style='Card.TLabel').pack(side='left')
        ttk.Label(row, text='%', style='Muted.TLabel', width=2).pack(side='right')
        entry = ttk.Entry(row, textvariable=self.fields[key], width=13, justify='right')
        entry.pack(side='right', padx=7)
        self.entries[key] = entry

    def _edited(self, key):
        if self._loading:
            return
        if key == 'opacity':
            self._sync_opacity()
        if key in VIEW_FIELDS:
            self.on_view()

    def _slide_opacity(self, position):
        if not self._loading:
            self.fields['opacity'].set(f'{float(position):.3f}')

    def _sync_opacity(self):
        try:
            value = float(self.fields['opacity'].get())
        except ValueError:
            return
        low, high = LIMITS['opacity']
        if math.isfinite(value) and low <= value <= high:
            self._opacity_value.set(value)

    def get_settings(self):
        """Return validated values without rounding loaded or manually entered numbers."""
        try:
            values = {key: getattr(self, key).get()
                      for key in ('enabled', 'show_robot', 'show_fur')}
        except tk.TclError as exc:
            raise ValueError('外壳显示开关不是有效值。') from exc
        values.update(mode=self.mode.get(), region=self.region.get())
        for key in LIMITS:
            try:
                values[key] = float(self.fields[key].get())
            except ValueError as exc:
                raise ValueError(f'{key} 不是有效数字，请检查外壳参数。') from exc
        return validate(values)

    def set_settings(self, settings):
        """Load valid settings silently; invalid input leaves the current panel intact."""
        values = validate(settings)
        self._loading = True
        try:
            for key in ('enabled', 'show_robot', 'show_fur'):
                getattr(self, key).set(values[key])
            for key, variable in self.fields.items():
                variable.set(str(values[key]))
            self._sync_opacity()
        finally:
            self._loading = False

    def set_status(self, text):
        self.status.set(text)

    def set_report(self, text):
        self.report.configure(state='normal')
        self.report.delete('1.0', 'end')
        self.report.insert('1.0', text)
        self.report.configure(state='disabled')
        self.report.yview_moveto(0.)

    def set_poses(self, names):
        """Replace available scan poses silently and select the first, if present."""
        names = tuple(names)
        self.poses.configure(values=names)
        self.pose.set(names[0] if names else '')

    def set_busy(self, busy):
        """Prevent duplicate checks and geometry actions while a check is running."""
        for button in self.buttons.values():
            button.state(['disabled'] if busy else ['!disabled'])
        self.poses.configure(state='disabled' if busy else 'readonly')
