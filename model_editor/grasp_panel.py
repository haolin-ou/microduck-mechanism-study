"""Standalone Tk controls for the mouth payload and head/neck experiment."""
import math
import tkinter as tk
from tkinter import ttk

from grasp_config import LIMITS, defaults, validate


STRUCTURE_FIELDS = frozenset(('enabled', 'mass_g', 'size_mm'))
ANGLE_FIELDS = (
    ('neck_deg', '颈部俯仰'),
    ('head_deg', '头部俯仰'),
    ('yaw_deg', '头部左右'),
    ('roll_deg', '头部侧倾'),
)


class GraspPanel(ttk.Frame):
    """Collect settings; the editor validates and performs each requested action."""

    def __init__(self, parent, on_change, on_pause, on_action, settings=None):
        super().__init__(parent, style='Card.TFrame', padding=12)
        self.on_change = on_change
        self.on_pause = on_pause
        self.on_action = on_action
        self._loading = True
        self.enabled = tk.BooleanVar(self)
        self.stabilize = tk.BooleanVar(self)
        self.status = tk.StringVar(self, '启用后点击“应用并重置”，即可执行夹持动作。')
        self.fields = {key: tk.StringVar(self) for key in LIMITS}
        self.entries = {}
        self.scales = {}
        self._scale_values = {}
        self.buttons = {}

        ttk.Checkbutton(self, text='启用嘴部夹持实验', variable=self.enabled).pack(anchor='w')
        payload = ttk.Frame(self, style='Card.TFrame')
        payload.pack(fill='x', pady=(10, 4))
        for column, (key, label, unit) in enumerate((('mass_g', '质量', 'g'),
                                                    ('size_mm', '边长', 'mm'))):
            row = ttk.Frame(payload, style='Card.TFrame')
            row.grid(row=0, column=column, sticky='ew', padx=(0, 12) if column == 0 else 0)
            payload.columnconfigure(column, weight=1)
            ttk.Label(row, text=label, style='Card.TLabel').pack(side='left')
            ttk.Label(row, text=unit, style='Muted.TLabel').pack(side='right')
            self.entries[key] = ttk.Entry(row, textvariable=self.fields[key], width=8, justify='right')
            self.entries[key].pack(side='right', padx=5)
        self._hint('启用、质量或边长修改后，需点击“应用并重置”。', pady=(0, 10))
        ttk.Label(self, textvariable=self.status, style='Muted.TLabel',
                  wraplength=340, justify='left').pack(anchor='w', pady=(0, 8))

        self._button(self, 'pickup', '低头夹取 → 抬头', primary=True).pack(fill='x', pady=3)
        for actions in ((('manual', '应用头颈姿态'), ('home', '回正头颈')),
                        (('grip', '夹住当前位置'), ('release', '松开物体'))):
            row = ttk.Frame(self, style='Card.TFrame')
            row.pack(fill='x', pady=3)
            for column, (action, label) in enumerate(actions):
                row.columnconfigure(column, weight=1, uniform='action')
                self._button(row, action, label).grid(row=0, column=column, sticky='ew',
                                                      padx=(0, 4) if column == 0 else (4, 0))
        self._button(self, 'walk', '持物稳定行走', primary=True).pack(fill='x', pady=3)

        ttk.Separator(self).pack(fill='x', pady=12)
        self._number_row('pick_neck_deg', '夹取时颈部俯仰', '°')
        self._number_row('move_seconds', '动作时长', '秒')
        self._number_row('walk_speed', '持物目标步速', 'm/s')
        ttk.Checkbutton(self, text='启用持物姿态稳定', variable=self.stabilize).pack(anchor='w', pady=5)
        self._hint('改变夹取角度后请应用并重置，重新摆放支座。步速是目标指令，过低时原策略可能不迈步。', pady=(0, 6))

        ttk.Separator(self).pack(fill='x', pady=10)
        ttk.Label(self, text='手动头颈姿态', style='Card.TLabel').pack(anchor='w')
        self._hint('角度均相对初始姿态；夹取后抬到此处设定的姿态。', pady=(4, 8))
        for key, label in ANGLE_FIELDS:
            self._number_row(key, label, '°')
            low, high = LIMITS[key]
            value = tk.DoubleVar(self)
            self._scale_values[key] = value
            scale = ttk.Scale(self, from_=low, to=high, variable=value,
                              command=lambda position, field=key: self._slide(field, position))
            scale.pack(fill='x', pady=(0, 7))
            self.scales[key] = scale
        self._hint('原模型没有嘴部开合关节，夹持使用可释放固定约束。'
                   '物体为有真实质量的方块。稳定只补偿姿态，不保证大负载步行；固定约束不模拟滑落。',
                   pady=(9, 0))

        self.enabled.trace_add('write', lambda *_: self._edited('enabled'))
        for key, variable in self.fields.items():
            variable.trace_add('write', lambda *_, field=key: self._edited(field))
        self.set_settings(defaults() if settings is None else settings)

    def _hint(self, text, pady=0):
        ttk.Label(self, text=text, style='Muted.TLabel', wraplength=340,
                  justify='left').pack(anchor='w', pady=pady)

    def _button(self, parent, action, label, primary=False):
        button = ttk.Button(parent, text=label, command=lambda: self.on_action(action),
                            style='Primary.TButton' if primary else 'TButton')
        self.buttons[action] = button
        return button

    def _number_row(self, key, label, unit):
        row = ttk.Frame(self, style='Card.TFrame')
        row.pack(fill='x', pady=4)
        ttk.Label(row, text=label, style='Card.TLabel').pack(side='left')
        ttk.Label(row, text=unit, style='Muted.TLabel', width=4).pack(side='right')
        entry = ttk.Entry(row, textvariable=self.fields[key], width=13, justify='right')
        entry.pack(side='right', padx=7)
        self.entries[key] = entry

    def _slide(self, key, position):
        if not self._loading:
            self.fields[key].set(f'{float(position):.1f}')

    def _edited(self, key):
        if self._loading:
            return
        if key in self._scale_values:
            self._sync_scale(key)
        if key in STRUCTURE_FIELDS:
            self.on_pause()
            self.on_change()

    def _sync_scale(self, key):
        try:
            value = float(self.fields[key].get())
        except ValueError:
            return
        low, high = LIMITS[key]
        if math.isfinite(value) and low <= value <= high:
            self._scale_values[key].set(value)

    def get_settings(self):
        """Return full-precision validated values, rejecting unfinished edits."""
        values = {'enabled': self.enabled.get(), 'stabilize': self.stabilize.get()}
        for key, variable in self.fields.items():
            try:
                values[key] = float(variable.get())
            except ValueError as exc:
                raise ValueError(f'{key} 不是有效数字，请检查夹持参数。') from exc
        return validate(values)

    def set_settings(self, settings):
        """Load valid settings without pausing or marking the editor dirty."""
        values = validate(settings)
        self._loading = True
        try:
            self.enabled.set(values['enabled'])
            self.stabilize.set(values['stabilize'])
            for key, variable in self.fields.items():
                variable.set(str(values[key]))
            for key in self._scale_values:
                self._sync_scale(key)
        finally:
            self._loading = False

    def set_status(self, text):
        self.status.set(text)
