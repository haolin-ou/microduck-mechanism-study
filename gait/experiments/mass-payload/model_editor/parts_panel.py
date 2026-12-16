"""Fixed part assembly controls; pending edits are applied by the main editor."""
from copy import deepcopy
from pathlib import Path
import tkinter as tk
from tkinter import colorchooser, filedialog, messagebox, ttk
import uuid

from parts import PARENTS, new_part, stl_size_mm, validate_parts


class PartsPanel(ttk.Frame):
    def __init__(self, parent, on_change, before_dialog, parts=None):
        super().__init__(parent, style='Card.TFrame', padding=(10, 10))
        self.on_change, self.before_dialog = on_change, before_dialog
        self._parts, self.selected_index, self._loading = [], None, False
        self.fields = {}
        self.slider_vars = {}
        self.name = tk.StringVar()
        self.parent_body = tk.StringVar(value=next(iter(PARENTS)))
        self.collision = tk.BooleanVar(value=True)
        self.source_units = tk.StringVar(value='米')
        self.color = '#D9D9D6'
        ttk.Label(self, text='添加零件 → 调整参数 → 应用并重置', style='Muted.TLabel').pack(anchor='w')
        add = ttk.Frame(self, style='Card.TFrame')
        add.pack(fill='x', pady=8)
        ttk.Button(add, text='一对翅膀', command=self.add_wings).pack(side='left')
        ttk.Button(add, text='添加外壳', command=self.add_shell).pack(side='left', padx=4)
        ttk.Button(add, text='导入 STL', command=self.import_stl).pack(side='left')
        source = ttk.Frame(self, style='Card.TFrame')
        source.pack(fill='x', pady=(0, 8))
        ttk.Label(source, text='STL 原坐标单位', style='Muted.TLabel').pack(side='left')
        ttk.Combobox(source, values=('米', '毫米'), textvariable=self.source_units, state='readonly', width=6).pack(side='right')
        self.listbox = tk.Listbox(self, height=4, exportselection=False, activestyle='none',
                                 bg='#f3f6fc', relief='flat', selectbackground='#2463eb')
        self.listbox.pack(fill='x')
        self.listbox.bind('<<ListboxSelect>>', self._selected)
        actions = ttk.Frame(self, style='Card.TFrame')
        actions.pack(fill='x', pady=6)
        ttk.Button(actions, text='复制所选', command=self.duplicate).pack(side='left')
        ttk.Button(actions, text='删除所选', command=self.remove_selected).pack(side='right')
        self.form = ttk.Frame(self, style='Card.TFrame')
        self.form.pack(fill='x')
        row = ttk.Frame(self.form, style='Card.TFrame')
        row.pack(fill='x', pady=(6, 4))
        ttk.Label(row, text='零件名称', style='Card.TLabel').pack(side='left')
        ttk.Entry(row, textvariable=self.name, width=20).pack(side='right')
        row = ttk.Frame(self.form, style='Card.TFrame')
        row.pack(fill='x', pady=4)
        ttk.Label(row, text='安装在', style='Card.TLabel').pack(side='left')
        ttk.Combobox(row, textvariable=self.parent_body, values=list(PARENTS), state='readonly', width=18).pack(side='right')
        for label, prefix, low, high, default in (
                ('位置（mm，沿安装部位的局部轴）', 'pos', -300, 300, 0),
                ('旋转角度（°，局部 XYZ 顺序）', 'rot', -180, 180, 0),
                ('完整尺寸（mm，零件自身 XYZ）', 'size', 2, 300, 30)):
            ttk.Label(self.form, text=label, style='Muted.TLabel', wraplength=310).pack(anchor='w', pady=(10, 4))
            for axis in 'xyz':
                self._number_row(f'{prefix}_{axis}', axis.upper(), low, high, default)
        ttk.Label(self.form, text='物理属性', style='Card.TLabel').pack(anchor='w', pady=(10, 4))
        self._number_row('mass_g', '重量 g', 0, 500, 10)
        self._number_row('thickness_mm', '壳厚 mm', .5, 20, 2)
        ttk.Checkbutton(self.form, text='参与碰撞（关闭后仍保留重量）', variable=self.collision).pack(anchor='w', pady=7)
        self.color_button = tk.Button(self.form, text='选择零件颜色', relief='flat', command=self.choose_color)
        self.color_button.pack(fill='x', ipady=6, pady=(0, 8))
        self.hint = tk.StringVar()
        ttk.Label(self.form, textvariable=self.hint, style='Muted.TLabel', wraplength=310, justify='left').pack(anchor='w')
        ttk.Label(self, text='固定装配，不新增活动关节。所有位置相对安装部位；尺寸和位置不会自动跟随左侧原模型比例缩放。',
                  style='Muted.TLabel', wraplength=310, justify='left').pack(anchor='w', pady=(10, 0))
        for variable in (self.name, self.parent_body, self.collision):
            variable.trace_add('write', self._changed)
        self.set_parts(parts or [])

    def _number_row(self, key, label, low, high, default):
        row = ttk.Frame(self.form, style='Card.TFrame')
        row.pack(fill='x', pady=2)
        ttk.Label(row, text=label, width=7, style='Muted.TLabel').pack(side='left')
        field = tk.StringVar(value=str(default))
        slider = tk.DoubleVar(value=default)
        self.fields[key], self.slider_vars[key] = field, slider
        entry = ttk.Entry(row, textvariable=field, width=7, justify='right')
        entry.pack(side='right')
        scale = ttk.Scale(row, from_=low, to=high, variable=slider,
                          command=lambda value, v=field: v.set(f'{float(value):.1f}'))
        scale.pack(side='left', fill='x', expand=True, padx=5)
        field.trace_add('write', self._changed)
        entry.bind('<FocusOut>', lambda _e, k=key: self._sync(k))

    def _sync(self, key):
        try:
            self.slider_vars[key].set(float(self.fields[key].get()))
        except ValueError:
            pass

    def _changed(self, *_args):
        if not self._loading and self.selected_index is not None:
            self.on_change()

    @staticmethod
    def _number_text(value):
        number = float(value)
        return str(int(number)) if number.is_integer() else repr(number)

    def _commit(self):
        if self.selected_index is None:
            return
        part = deepcopy(self._parts[self.selected_index])
        part.update(name=self.name.get(), parent=PARENTS[self.parent_body.get()],
                    collision=self.collision.get(), color=self.color)
        try:
            for prefix, key in (('pos', 'pos_mm'), ('rot', 'rot_deg'), ('size', 'size_mm')):
                part[key] = [float(self.fields[f'{prefix}_{axis}'].get()) for axis in 'xyz']
            part['mass_g'] = float(self.fields['mass_g'].get())
            part['thickness_mm'] = float(self.fields['thickness_mm'].get())
        except ValueError as exc:
            raise ValueError('零件参数必须是有效数字。') from exc
        checked = validate_parts([part])[0]
        self._parts[self.selected_index] = checked
        self.listbox.delete(self.selected_index)
        self.listbox.insert(self.selected_index, checked['name'])
        self.listbox.selection_set(self.selected_index)

    def get_parts(self):
        self._commit()
        return validate_parts(self._parts)

    def set_parts(self, parts):
        self._parts = validate_parts(parts)
        self.listbox.delete(0, 'end')
        for part in self._parts:
            self.listbox.insert('end', part['name'])
        self._show(len(self._parts) - 1 if self._parts else None)
        self.on_change()

    def _show(self, index):
        self._loading = True
        try:
            self.selected_index = index
            self.listbox.selection_clear(0, 'end')
            if index is None:
                self.form.pack_forget()
                return
            self.form.pack(fill='x', before=self.winfo_children()[-1])
            self.listbox.selection_set(index)
            self.listbox.see(index)
            part = self._parts[index]
            self.name.set(part['name'])
            self.parent_body.set(next(label for label, body in PARENTS.items() if body == part['parent']))
            self.collision.set(part['collision'])
            self.color = part['color']
            for prefix, key in (('pos', 'pos_mm'), ('rot', 'rot_deg'), ('size', 'size_mm')):
                for axis, value in zip('xyz', part[key]):
                    self.fields[f'{prefix}_{axis}'].set(self._number_text(value))
                    self.slider_vars[f'{prefix}_{axis}'].set(value)
            for key in ('mass_g', 'thickness_mm'):
                self.fields[key].set(self._number_text(part[key]))
                self.slider_vars[key].set(part[key])
            self._paint_button()
            self.hint.set({'wing': '简易椭球翅膀；重量与惯量按均匀椭球计算。壳厚对此零件无效。',
                           'shell': '底部开口的五面外壳；碰撞由各面组成，保留空腔。壳厚必须小于最小尺寸的一半。',
                           'mesh': '导入 STL 已按包围盒居中。碰撞与惯量使用同尺寸实心盒近似；壳厚无效。复杂凹形请拆件导入。关闭碰撞且设为 0 g 可用作纯外观外壳。'}[part['kind']])
        finally:
            self._loading = False

    def _selected(self, _event):
        chosen = self.listbox.curselection()
        if not chosen or chosen[0] == self.selected_index:
            return
        new_index = chosen[0]
        try:
            self._commit()
            self._show(new_index)
        except ValueError as exc:
            self.listbox.selection_clear(0, 'end')
            if self.selected_index is not None:
                self.listbox.selection_set(self.selected_index)
            messagebox.showerror('请先修正当前零件', str(exc), parent=self.winfo_toplevel())

    def _add(self, parts):
        try:
            self.set_parts(self.get_parts() + parts)
        except ValueError as exc:
            messagebox.showerror('无法添加零件', str(exc), parent=self.winfo_toplevel())

    def add_wings(self):
        self._add([new_part('wing', side=1), new_part('wing', side=-1)])

    def add_shell(self):
        self._add([new_part('shell')])

    def import_stl(self):
        self.before_dialog()
        source = filedialog.askopenfilename(parent=self.winfo_toplevel(), title='导入二进制 STL 零件',
                                           filetypes=[('二进制 STL', '*.stl')])
        if not source:
            return
        try:
            part = new_part('mesh', mesh_file=source)
            part['size_mm'] = stl_size_mm(Path(source), unit='mm' if self.source_units.get() == '毫米' else 'm')
            part['name'] = Path(source).stem[:80]
            validate_parts([part])
            self._add([part])
        except (ValueError, OSError) as exc:
            messagebox.showerror('STL 无法导入', f'{exc}\n\n请检查“STL 原坐标单位”，各轴尺寸需要在 2～300 mm 内。', parent=self.winfo_toplevel())

    def duplicate(self):
        if self.selected_index is None:
            return
        try:
            source = self.get_parts()[self.selected_index]
            copied = deepcopy(source)
            copied.update(id=uuid.uuid4().hex, name=(source['name'][:76] + ' 副本'))
            copied['pos_mm'][1] = min(300, copied['pos_mm'][1] + 10)
            self._add([copied])
        except ValueError as exc:
            messagebox.showerror('无法复制', str(exc), parent=self.winfo_toplevel())

    def remove_selected(self):
        if self.selected_index is not None:
            remaining = deepcopy(self._parts)
            remaining.pop(self.selected_index)
            self.set_parts(remaining)

    def choose_color(self):
        self.before_dialog()
        _, color = colorchooser.askcolor(parent=self.winfo_toplevel(), color=self.color, title='零件颜色')
        if color is not None:
            self.color = color.upper()
            self._paint_button()
            self._changed()

    def _paint_button(self):
        rgb = [int(self.color[i:i+2], 16) for i in (1, 3, 5)]
        foreground = '#17243A' if sum(rgb) > 400 else 'white'
        self.color_button.configure(bg=self.color, activebackground=self.color, fg=foreground)
