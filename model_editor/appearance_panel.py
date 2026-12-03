"""Small Tk panel for choosing paint colors by robot region."""
import tkinter as tk
from tkinter import colorchooser, ttk

from appearance import COLOR_GROUPS, validate_colors


class AppearancePanel(ttk.Frame):
    def __init__(self, parent, on_change, before_dialog, colors=None):
        super().__init__(parent, style='Card.TFrame', padding=(10, 12))
        self.colors = validate_colors(colors)
        self.on_change = on_change
        self.before_dialog = before_dialog
        self.swatches = {}
        self.labels = {}
        self.groups = {group.key: group for group in COLOR_GROUPS}
        ttk.Label(self, text='选择部位颜色，再点击“应用并重置”。',
                  style='Muted.TLabel', wraplength=310).pack(anchor='w', pady=(0, 10))
        for group in COLOR_GROUPS:
            row = ttk.Frame(self, style='Card.TFrame', padding=(0, 5))
            row.pack(fill='x')
            ttk.Label(row, text=group.label, style='Card.TLabel').grid(row=0, column=0, sticky='w')
            label = ttk.Label(row, style='Muted.TLabel')
            label.grid(row=1, column=0, sticky='w', pady=(3, 0))
            row.grid_columnconfigure(0, weight=1)
            swatch = tk.Button(row, width=3, relief='flat', borderwidth=0,
                               command=lambda key=group.key: self.choose(key))
            swatch.grid(row=0, column=1, rowspan=2, padx=(5, 8), ipady=4)
            ttk.Button(row, text='选颜色', command=lambda key=group.key: self.choose(key)).grid(row=0, column=2, rowspan=2)
            self.swatches[group.key], self.labels[group.key] = swatch, label
            ttk.Separator(self).pack(fill='x')
        ttk.Button(self, text='恢复全部原配色', command=lambda: self.set_colors({})).pack(fill='x', pady=(14, 10))
        ttk.Label(self, text='配色会随方案保存，只改变可见表面，不改变质量或碰撞。\n'
                  '新增外壳需单独建模、装配；这里修改已有部件的颜色。',
                  style='Muted.TLabel', wraplength=310, justify='left').pack(anchor='w')
        self._refresh()

    def get_colors(self):
        return validate_colors(self.colors)

    def set_colors(self, colors):
        self.colors = validate_colors(colors)
        self._refresh()
        self.on_change()

    def choose(self, key):
        group = self.groups[key]
        self.before_dialog()
        _, color = colorchooser.askcolor(color=self.colors.get(key, group.sample),
            parent=self.winfo_toplevel(), title='选择' + group.label + '颜色')
        if color is not None:
            self.set_colors(self.colors | {key: color})

    def _refresh(self):
        for key, group in self.groups.items():
            color = self.colors.get(key, group.sample)
            self.swatches[key].configure(bg=color, activebackground=color)
            self.labels[key].configure(text=self.colors.get(key, '原配色'))
