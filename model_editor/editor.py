"""Chinese desktop parameter editor with a real MuJoCo preview."""
from __future__ import annotations

import argparse
from copy import deepcopy
import json
import queue
import threading
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import mujoco
import numpy as np
from PIL import Image, ImageTk

from model import PARAMETERS, defaults, load_design, load_configuration, save_preset, validate, build_scene
from appearance import validate_colors
from appearance_panel import AppearancePanel
from parts import validate_parts
from parts_panel import PartsPanel
from runtime import EditorSession
from servo_panel import ServoPanel
from grasp_panel import GraspPanel
from shell_panel import ShellPanel, defaults as shell_defaults, validate as validate_shell
from shell_geometry import bounds_for_geoms, scale_parts, settings_from_parts, robot_region
import shell_inspection
from grasp_config import validate as validate_grasp
from model import load_editor_configuration
from servos import validate_servos, motor_masses

BG = '#f2f4f8'
INK = '#17243a'
MUTED = '#64748b'
BLUE = '#2463eb'
PHYSICAL = {'torso_mass_scale', 'torso_com_x_mm', 'torso_com_z_mm', 'friction'}
MODES = {'慢步频': 'tempo', '原版步态': 'walk'}


class EditorApp:
    def __init__(self, root, project, work, *, start_loop=True, initial_values=None, initial_colors=None, initial_parts=None, initial_servos=None, initial_grasp=None, posture='tempo'):
        self.root = root
        self.project = Path(project).resolve()
        self.session = EditorSession(self.project, Path(work))
        self.renderer = None
        self.running = False
        self.walking = False
        self.dirty = False
        self.closed = False
        self._render_error = None
        self._loading = True
        self._loop_id = None
        self._photo = None
        self._shell_view = shell_defaults()
        self._shell_report = None
        self._shell_preview_data = None
        self._shell_preview_pose = None
        self._shell_geometry = {}
        self._shell_reference_qpos = None
        self._shell_results = queue.Queue()
        self._shell_job_serial = 0
        self._shell_pending = None
        self._shell_poll_id = None
        self._shell_work = Path(work).resolve() / 'shell-inspections'
        self.shell_enabled = tk.BooleanVar(root, value=True)
        self.shell_dimensions = tk.StringVar(root, value='正在测量初始站姿…')
        self._accumulator = 0.0
        self.fields = {}
        self.slider_vars = {}
        self.parameter_widgets = {}
        self.initial_colors = validate_colors(initial_colors)
        self.initial_parts = validate_parts(initial_parts)
        self.initial_servos = validate_servos(initial_servos)
        self.initial_grasp = validate_grasp(initial_grasp)
        self.overall_info = tk.StringVar(value="正在读取模型尺寸与重量…")
        self._scroll_panels = []
        self.mode = tk.StringVar(value=next(label for label, code in MODES.items() if code == posture))
        self.state = tk.StringVar(value='正在加载原始模型…')
        self.detail = tk.StringVar(value='')
        self.pending = tk.StringVar(value='默认参数')
        self.collisions = tk.BooleanVar(value=False)
        self.joints = tk.BooleanVar(value=False)
        self.com = tk.BooleanVar(value=False)
        self.camera = mujoco.MjvCamera()
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.distance = .67
        self.camera.azimuth = 135.0
        self.camera.elevation = -16.0
        self.options = mujoco.MjvOption()
        self.options.sitegroup[:] = 0
        self.last_pointer = None
        self._make_ui()
        if self.initial_parts:
            self.notebook.select(4)
        if self.initial_grasp["enabled"]:
            self.notebook.select(6)
        if any('shell_reference' in part for part in self.initial_parts):
            self.notebook.select(7)
        if initial_values is not None:
            self.set_fields(initial_values)
        self._loading = False
        self.apply()
        self._previous_time = time.perf_counter()
        if start_loop:
            self._tick()

    def _make_ui(self):
        root = self.root
        root.title('Microduck · 模型调节器 · 嘴部夹持与颈部动作版')
        root.geometry('1400x900')
        root.minsize(1120, 720)
        root.configure(bg=BG)
        root.option_add('*Font', '{Microsoft YaHei UI} 10')
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('.', font=('Microsoft YaHei UI', 10))
        style.configure('TFrame', background=BG)
        style.configure('Card.TFrame', background='white')
        style.configure('TLabel', background=BG, foreground=INK)
        style.configure('Card.TLabel', background='white', foreground=INK)
        style.configure('Muted.TLabel', background='white', foreground=MUTED, font=('Microsoft YaHei UI', 9))
        style.configure('TButton', padding=(12, 8), background='#e7edf6', foreground=INK, borderwidth=0)
        style.map('TButton', background=[('active', '#dce5f2'), ('disabled', '#edf1f6')])
        style.configure('Primary.TButton', background=BLUE, foreground='white')
        style.map('Primary.TButton', background=[('active', '#1d4ed8'), ('disabled', '#94ace2')])
        style.configure('TNotebook', background='white', borderwidth=0)
        style.configure('TNotebook.Tab', padding=(9, 10), background='#edf1f7')
        style.map('TNotebook.Tab', background=[('selected', 'white')], foreground=[('selected', BLUE)])
        style.configure('TCheckbutton', background='white', foreground=MUTED)
        style.configure('Horizontal.TScale', background='white', troughcolor='#e5ebf5')

        top = tk.Frame(root, bg=BG)
        top.pack(fill='x', padx=24, pady=(19, 14))
        brand = tk.Frame(top, bg=BG)
        brand.pack(side='left')
        tk.Label(brand, text='MICRODUCK  /  模型调节器', bg=BG, fg=INK,
                 font=('Microsoft YaHei UI', 19, 'bold')).pack(anchor='w')
        tk.Label(brand, text='调整结构与物理参数，直接在仿真中试一试。', bg=BG, fg=MUTED).pack(anchor='w', pady=(4, 0))
        for text, action in [('导出场景', self.export_scene), ('保存方案', self.save), ('打开方案', self.load)]:
            ttk.Button(top, text=text, command=action).pack(side='right', padx=(8, 0))

        content = tk.Frame(root, bg=BG)
        content.pack(fill='both', expand=True, padx=24, pady=(0, 20))
        content.grid_columnconfigure(0, weight=1)
        content.grid_columnconfigure(1, minsize=424)
        content.grid_rowconfigure(0, weight=1)
        left = tk.Frame(content, bg='white', highlightbackground='#dfe5ee', highlightthickness=1)
        left.grid(row=0, column=0, sticky='nsew', padx=(0, 16))
        heading = tk.Frame(left, bg='white')
        heading.pack(fill='x', padx=18, pady=(16, 10))
        tk.Label(heading, text='三维预览', bg='white', fg=INK,
                 font=('Microsoft YaHei UI', 13, 'bold')).pack(side='left')
        tk.Label(heading, text='拖动旋转 · 滚轮缩放', bg='white', fg=MUTED,
                 font=('Microsoft YaHei UI', 9)).pack(side='right')
        self.viewport = tk.Label(left, bg='#dae3ed', borderwidth=0)
        self.viewport.pack(fill='both', expand=True, padx=12)
        self.viewport.bind('<ButtonPress-1>', self._pointer_down)
        self.viewport.bind('<B1-Motion>', self._pointer_move)
        self.viewport.bind('<ButtonRelease-1>', lambda _e: setattr(self, 'last_pointer', None))
        self.viewport.bind('<MouseWheel>', self._scroll)
        views = ttk.Frame(left, style='Card.TFrame')
        views.pack(fill='x', padx=17, pady=10)
        for label, value in [('显示碰撞体', self.collisions), ('显示关节', self.joints), ('显示重心', self.com)]:
            ttk.Checkbutton(views, text=label, variable=value).pack(side='left', padx=(0, 12))
        ttk.Checkbutton(views, text='外壳：有 / 无', variable=self.shell_enabled,
                        command=lambda: self.shell_panel.enabled.set(self.shell_enabled.get())).pack(side='left')
        ttk.Button(views, text='视角复位', command=self.reset_camera).pack(side='right')
        status = tk.Frame(left, bg='#f5f8fc')
        status.pack(fill='x', padx=12, pady=(0, 12))
        tk.Label(status, textvariable=self.state, bg='#f5f8fc', fg=INK,
                 font=('Microsoft YaHei UI', 11, 'bold'), anchor='w').pack(fill='x', padx=12, pady=(10, 2))
        tk.Label(status, textvariable=self.detail, bg='#f5f8fc', fg=MUTED, anchor='w').pack(fill='x', padx=12, pady=(0, 10))
        controls = ttk.Frame(left, style='Card.TFrame')
        controls.pack(fill='x', padx=17, pady=(0, 15))
        combo = ttk.Combobox(controls, values=list(MODES), textvariable=self.mode, state='readonly', width=10)
        combo.pack(side='left', padx=(0, 8))
        combo.bind('<<ComboboxSelected>>', lambda _e: self.mark_dirty())
        self.walk_button = ttk.Button(controls, text='开始试走', style='Primary.TButton', command=self.start_walking)
        self.walk_button.pack(side='left', padx=(0, 6))
        ttk.Button(controls, text='站立', command=self.stand).pack(side='left', padx=(0, 6))
        ttk.Button(controls, text='暂停', command=self.pause).pack(side='left', padx=(0, 6))
        ttk.Button(controls, text='复位', command=self.reset).pack(side='left')

        panel = tk.Frame(content, bg='white', width=424, highlightbackground='#dfe5ee', highlightthickness=1)
        panel.grid(row=0, column=1, sticky='nsew')
        panel.grid_propagate(False)
        panel.grid_columnconfigure(0, weight=1)
        panel.grid_rowconfigure(1, weight=1)
        tk.Label(panel, text='模型参数', bg='white', fg=INK,
                 font=('Microsoft YaHei UI', 13, 'bold')).grid(row=0, column=0, sticky='w', padx=18, pady=(18, 12))
        notebook = ttk.Notebook(panel)
        self.notebook = notebook
        notebook.grid(row=1, column=0, sticky='nsew', padx=7)
        tabs = {}
        for title in ('整体', '结构', '物理', '颜色', '装配', '舵机', '夹持', '外壳'):
            outer = ttk.Frame(notebook, style='Card.TFrame')
            notebook.add(outer, text=title)
            canvas = tk.Canvas(outer, bg='white', highlightthickness=0, width=350)
            scroll = ttk.Scrollbar(outer, orient='vertical', command=canvas.yview)
            canvas.configure(yscrollcommand=scroll.set)
            scroll.pack(side='right', fill='y')
            canvas.pack(side='left', fill='both', expand=True)
            inner = ttk.Frame(canvas, style='Card.TFrame')
            window = canvas.create_window((0, 0), window=inner, anchor='nw')
            inner.bind('<Configure>', lambda _e, c=canvas: c.configure(scrollregion=c.bbox('all')))
            canvas.bind('<Configure>', lambda e, c=canvas, w=window: c.itemconfigure(w, width=e.width))
            self._scroll_panels.append(canvas)
            tabs[title] = inner
        ttk.Label(tabs['整体'], text='已应用模型 · 初始站姿', style='Card.TLabel',
                  font=('Microsoft YaHei UI', 11, 'bold')).pack(anchor='w', padx=12, pady=(16,7))
        ttk.Label(tabs['整体'], textvariable=self.overall_info, style='Card.TLabel',
                  wraplength=360, justify='left').pack(anchor='w', padx=12, pady=(0,16))
        for parameter in PARAMETERS:
            group = '整体' if parameter.group == '整体' else ('物理' if parameter.key in PHYSICAL else '结构')
            parent = tabs[group]
            self._parameter_row(parent, parameter)
        self.appearance_panel = AppearancePanel(tabs['颜色'], self.mark_dirty, self.pause, self.initial_colors)
        self.appearance_panel.pack(fill='x')
        self.parts_panel = PartsPanel(tabs['装配'], self.mark_dirty, self.pause, self.initial_parts)
        self.parts_panel.pack(fill='x')
        self.servo_panel = ServoPanel(tabs['舵机'], self.mark_dirty, self.pause, self.initial_servos, on_apply=self.apply)
        self.servo_panel.pack(fill='x')
        self.grasp_panel = GraspPanel(tabs['夹持'], self.mark_dirty, self.pause, self.grasp_action, self.initial_grasp)
        self.grasp_panel.pack(fill='x')
        self.shell_panel = ShellPanel(tabs['外壳'], self.shell_view_changed, self.shell_action)
        self.shell_panel.pack(fill='x')
        ttk.Label(self.shell_panel, textvariable=self.shell_dimensions, style='Muted.TLabel',
                  wraplength=340, justify='left').pack(anchor='w', pady=(0, 7),
                    before=self.shell_panel.winfo_children()[0])
        self.shell_panel.buttons['fit27'].configure(text='适配原型高度')
        ttk.Label(tabs['整体'], text='尺寸包含新增零件；整体高度按初始站姿测量。目标高度为 0 时，尺寸由结构页决定。\n\n目标重量为 0 时，重量随结构和舵机设置计算；设置目标重量后，只调整剩余结构质量，各舵机质量保持不变。',
                  style='Muted.TLabel', wraplength=350, justify='left').pack(anchor='w', padx=12, pady=14)

        bottom = tk.Frame(panel, bg='white')
        bottom.grid(row=2, column=0, sticky='ew', padx=17, pady=(8, 16))
        self.pending_label = tk.Label(bottom, textvariable=self.pending, bg='white', fg=MUTED, anchor='w')
        self.pending_label.pack(fill='x', pady=(0, 7))
        self.apply_button = ttk.Button(bottom, text='应用并重置', style='Primary.TButton', command=self.apply)
        self.apply_button.pack(fill='x')
        ttk.Button(bottom, text='恢复默认模型', command=self.restore_defaults).pack(fill='x', pady=(8, 0))
        tk.Label(bottom, text='修改后先看静态预览，再点击“开始试走”。\n结构变化可能影响平衡，控制策略不会自动重训。',
                 bg='white', fg=MUTED, font=('Microsoft YaHei UI', 9), justify='left', anchor='w',
                 wraplength=344).pack(fill='x', pady=(12, 0))
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.bind('<FocusOut>', self._focus_out)
        root.bind('<Escape>', lambda _e: self.pause())
        root.bind('<MouseWheel>', self._panel_scroll, add='+')

    def _panel_scroll(self, event):
        # Tk sends wheel events to the child under the pointer, not the canvas.
        # Route descendants to their scroll page; listboxes keep their own scroll.
        if event.widget.winfo_class() in ('Listbox', 'TCombobox', 'Text'):
            return
        for canvas in self._scroll_panels:
            if str(event.widget) == str(canvas) or str(event.widget).startswith(str(canvas) + '.'):
                canvas.yview_scroll(-int(event.delta / 120), 'units')
                return 'break'

    def _parameter_row(self, parent, p):
        row = ttk.Frame(parent, style='Card.TFrame', padding=(11, 13, 11, 10))
        row.pack(fill='x')
        header = ttk.Frame(row, style='Card.TFrame')
        header.pack(fill='x')
        ttk.Label(header, text=p.label, style='Card.TLabel').pack(side='left')
        ttk.Label(header, text=p.unit, style='Muted.TLabel').pack(side='right', padx=(5, 0))
        field = tk.StringVar(value=self._number(p.default))
        self.fields[p.key] = field
        entry = ttk.Entry(header, textvariable=field, width=7, justify='right')
        entry.pack(side='right')
        slider = tk.DoubleVar(value=p.default)
        self.slider_vars[p.key] = slider
        scale = ttk.Scale(row, from_=p.minimum, to=p.maximum, variable=slider,
                          command=lambda value, param=p: self._slider_change(param, value))
        scale.pack(fill='x', pady=(8, 4))
        ttk.Label(row, text=f'{p.minimum:g} ～ {p.maximum:g} {p.unit} · {p.description}',
                  style='Muted.TLabel', wraplength=312, justify='left').pack(anchor='w')
        ttk.Separator(parent).pack(fill='x', padx=12)
        field.trace_add('write', lambda *_args: self.mark_dirty())
        entry.bind('<FocusOut>', lambda _e, param=p: self._sync_slider(param))
        self.parameter_widgets[p.key] = (entry, scale)

    @staticmethod
    def _number(value):
        number = float(value)
        return str(int(number)) if number.is_integer() else repr(number)

    def _slider_change(self, p, value):
        quantized = round(round((float(value) - p.minimum) / p.step) * p.step + p.minimum, 10)
        if p.key == 'overall_height_mm' and 0 < quantized < 100:
            quantized = 0. if quantized < 50 else 100.
        self.fields[p.key].set(self._number(min(p.maximum, max(p.minimum, quantized))))

    def _sync_slider(self, p):
        try:
            value = float(self.fields[p.key].get())
            if math.isfinite(value) and p.minimum <= value <= p.maximum:
                self.slider_vars[p.key].set(value)
        except ValueError:
            pass

    def mark_dirty(self):
        if self._loading:
            return
        self._invalidate_shell_report('模型已改动，请应用后重新检查。')
        self.dirty = True
        self.pending.set('● 有未应用的修改')
        self.pending_label.configure(fg='#b56b12')

    def collect(self):
        try:
            return validate({key: float(var.get()) for key, var in self.fields.items()})
        except (ValueError, tk.TclError) as exc:
            raise ValueError('请检查参数是否为范围内的数字。\n' + str(exc)) from exc

    def set_fields(self, values):
        self._loading = True
        try:
            for key, value in validate(values).items():
                self.fields[key].set(self._number(value))
                self.slider_vars[key].set(value)
        finally:
            self._loading = False
        self.mark_dirty()

    def apply(self):
        self.pause()
        self.state.set('正在应用参数…')
        self.root.update_idletasks()
        old = (self.session.sim, self.session.values, self.session.scene_path, self.session.colors, self.session.parts, self.session.servos, self.session.summary, self.session.grasp)
        new_renderer = None
        try:
            values = self.collect()
            sim = self.session.apply(values, MODES[self.mode.get()], colors=self.appearance_panel.get_colors(),
                                     parts=self.parts_panel.get_parts(), servos=self.servo_panel.get_servos(), grasp=self.grasp_panel.get_settings())
            sim.model.vis.global_.offwidth = 900
            sim.model.vis.global_.offheight = 600
            # Renderer.close frees GPU resources in the current context. Close
            # the old context before allocating a new one, or those deletions
            # can invalidate the new renderer on Windows (a black viewport).
            if self.renderer is not None:
                self.renderer.close()
                self.renderer = None
            new_renderer = mujoco.Renderer(sim.model, height=600, width=900)
        except Exception as exc:
            self.session.sim, self.session.values, self.session.scene_path, self.session.colors, self.session.parts, self.session.servos, self.session.summary, self.session.grasp = old
            if self.renderer is None and old[0] is not None:
                self.renderer = mujoco.Renderer(old[0].model, height=600, width=900)
            self.session.prune()
            self.state.set('应用失败 · 保留上一次模型')
            messagebox.showerror('参数没有应用', str(exc), parent=self.root)
            return False
        self.renderer = new_renderer
        self._invalidate_shell_report('模型已应用，请重新检查当前外壳。')
        self._shell_geometry = shell_inspection.geometry_map(sim.model, self.session.parts)
        self._shell_reference_qpos = sim.data.qpos.copy()
        heights = {}
        for kind in ('robot', 'shell'):
            ids = [gid for gid, info in self._shell_geometry.items() if info['kind'] == kind]
            low, high = bounds_for_geoms(sim.model, sim.data, ids)
            heights[kind] = None if low is None else (high[2] - low[2]) * 1000
        shell_height = ('未载入外壳' if heights['shell'] is None else f"外壳高 {heights['shell']:.1f} mm（含毛发）")
        self.shell_dimensions.set(f"初始站姿 · 原型机高 {heights['robot']:.1f} mm / {shell_height}")
        self.shell_panel.set_settings(self._shell_view | settings_from_parts(self.session.parts))
        self._render_error = None
        self.session.prune()
        self._accumulator = 0.0
        self.dirty = False
        self.pending.set('✓ 参数已应用')
        self.pending_label.configure(fg='#1b806c')
        self.state.set('静态预览 · 点击“开始试走”验证')
        self._center_camera()
        self.servo_panel.set_automatic_masses(motor_masses(self.session.values, {}, float(sim.model.numeric('editor_overall_scale').data[0])))
        self._update_metrics()
        self._show_frame(self.render_frame())
        return True

    def restore_defaults(self):
        self.set_fields(defaults())
        self.appearance_panel.set_colors({})
        self.parts_panel.set_parts([])
        self.servo_panel.set_servos({})
        self.grasp_panel.set_settings(validate_grasp())
        self.apply()

    def grasp_action(self, action):
        if not self._require_applied():return False
        try:
            settings = self.grasp_panel.get_settings()
            controller = self.session.sim.grasp
            controller.configure_motion(settings)
            if action == 'pickup':controller.pickup()
            elif action == 'manual':controller.manual()
            elif action == 'home':controller.manual(home=True)
            elif action == 'grip':controller.grip()
            elif action == 'release':controller.release()
            elif action == 'walk':
                controller.require_enabled()
                if not controller.held:raise ValueError('请先夹住物体，再开始持物行走。')
                settings = settings | {'stabilize': True}
                controller.configure_motion(settings)
                self.grasp_panel.set_settings(settings)
                controller.manual()
            else:raise ValueError('未知夹持动作。')
            self.session.grasp = settings.copy()
            self._leave_shell_preview()
            self.running = True
            if action == 'walk':self.walking = True
            elif action not in ('manual', 'home'):self.walking = False
            self.walk_button.configure(text='停止行走' if self.walking else '开始试走')
            self.state.set('持物稳定行走 · 观察负载与平衡' if self.walking else '正在执行头颈动作')
            self._update_metrics()
            return True
        except Exception as exc:
            self.pause()
            self.grasp_panel.set_status(str(exc))
            self.state.set('夹持动作未执行 · 请检查设置')
            messagebox.showerror('夹持动作提示', str(exc), parent=self.root)
            return False

    def _require_applied(self):
        if self.dirty:
            self.state.set('请先点击“应用并重置”，再试走')
            return False
        return self.session.sim is not None

    def start_walking(self):
        if not self._require_applied():
            return
        self._leave_shell_preview()
        self.running = True
        self.walking = not self.walking
        self.walk_button.configure(text='停止行走' if self.walking else '开始试走')
        self.state.set('正在试走 · 观察双脚接触与身体平衡' if self.walking else '正在站立')

    def stand(self):
        if not self._require_applied():
            return
        self._leave_shell_preview()
        self.running, self.walking = True, False
        self.walk_button.configure(text='开始试走')
        self.state.set('正在站立 · 重力与接触已启用')

    def pause(self):
        self.running = self.walking = False
        self._accumulator = 0.0
        if hasattr(self, 'walk_button'):
            self.walk_button.configure(text='开始试走')
        self.state.set('已暂停 · 可以旋转模型或调整参数')

    def reset(self):
        self.pause()
        self._leave_shell_preview()
        self.session.reset()
        self._center_camera()
        self.state.set('已复位 · 静态预览')

    def reset_camera(self):
        self.camera.distance = .67
        self.camera.azimuth = 135.0
        self.camera.elevation = -16.0
        self._center_camera()

    def _center_camera(self):
        if self.session.sim is not None:
            self.camera.lookat[:] = self.session.sim.data.qpos[:3]
            self.camera.lookat[2] += .025

    def _pointer_down(self, event):
        self.last_pointer = (event.x, event.y)
        self.viewport.focus_set()

    def _pointer_move(self, event):
        if self.last_pointer:
            x, y = self.last_pointer
            self.camera.azimuth = (self.camera.azimuth - (event.x - x) * .35) % 360
            self.camera.elevation = float(np.clip(self.camera.elevation - (event.y - y) * .35, -85, 20))
        self.last_pointer = (event.x, event.y)

    def _scroll(self, event):
        self.camera.distance = float(np.clip(self.camera.distance * math.exp(-event.delta / 120 * .12), .22, 2.5))

    def _focus_out(self, _event):
        # Focus changes between this application's widgets must not stop playback.
        def check():
            if not self.closed and self.root.focus_displayof() is None and self.running:
                self.pause()
                self.state.set('窗口失去焦点 · 已暂停')
        self.root.after_idle(check)

    def advance(self, elapsed):
        sim = self.session.sim
        if not self.running or sim is None:
            self._accumulator = 0
            return
        self._leave_shell_preview()
        self._accumulator = min(self._accumulator + max(0, elapsed), .1)
        while self._accumulator + 1e-12 >= sim.control_dt:
            speed = sim.grasp.settings['walk_speed'] if sim.grasp.held else .4
            sim.step((speed, 0, 0) if self.walking else (0, 0, 0))
            self._accumulator -= sim.control_dt
            if sim.uprightness() < .45:
                self.pause()
                self.state.set('模型失衡 · 已暂停，请复位或减小改动')
                break

    def render_frame(self):
        sim = self.session.sim
        if sim is None or self.renderer is None:
            return np.zeros((600, 900, 3), dtype=np.uint8)
        has_shell = any(info['kind'] == 'shell' for info in self._shell_geometry.values())
        self.options.geomgroup[2] = int(has_shell or not self.collisions.get())
        self.options.geomgroup[3] = int(self.collisions.get())
        self.options.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = self.joints.get()
        self.options.flags[mujoco.mjtVisFlag.mjVIS_COM] = self.com.get()
        data = self._shell_preview_data if self._shell_preview_data is not None else sim.data
        self.renderer.update_scene(data, camera=self.camera, scene_option=self.options)
        self._style_shell_scene()
        return self.renderer.render().copy()

    def shell_view_changed(self):
        """View controls remain usable even while a scale field is unfinished."""
        if self._loading:
            return
        panel = self.shell_panel
        try:
            previous_region = self._shell_view['region']
            self._shell_view = validate_shell(self._shell_view | dict(
                enabled=panel.enabled.get(), show_robot=panel.show_robot.get(),
                show_fur=panel.show_fur.get(), mode=panel.mode.get(),
                region=panel.region.get(), opacity=float(panel.fields['opacity'].get())))
            self.shell_enabled.set(self._shell_view['enabled'])
            if self._shell_report is not None:
                panel.set_report(shell_inspection.format_report(self._shell_report, panel.region.get()))
            if panel.region.get() != previous_region:
                self._focus_shell_region()
            self._show_frame(self.render_frame())
        except (ValueError, tk.TclError) as exc:
            panel.set_status('显示参数未应用：' + str(exc))

    def _focus_shell_region(self):
        sim = self.session.sim
        if sim is None:
            return
        region = shell_inspection.REGIONS[self._shell_view['region']]
        ids = [gid for gid, info in self._shell_geometry.items()
               if (region is None or info['region'] == region)
               and info['kind'] == ('shell' if self._shell_view['enabled'] else 'robot')]
        data = self._shell_preview_data if self._shell_preview_data is not None else sim.data
        low, high = bounds_for_geoms(sim.model, data, ids)
        if low is not None:
            self.camera.lookat[:] = (low + high) / 2
            self.camera.distance = max(.3, float(np.linalg.norm(high - low)) * 2)

    def _invalidate_shell_report(self, status='模型已改变，请重新检查。'):
        self._shell_job_serial += 1
        self._shell_pending = None
        self._shell_report = None
        self._shell_preview_data = None
        self._shell_preview_pose = None
        if hasattr(self, 'shell_panel'):
            self.shell_panel.set_poses([])
            self.shell_panel.set_report('尚无当前模型的检查报告。')
            self.shell_panel.set_status(status)
            self.shell_panel.set_busy(False)

    def _leave_shell_preview(self):
        had_preview = self._shell_preview_data is not None
        self._shell_preview_data = None
        self._shell_preview_pose = None
        if had_preview and hasattr(self, 'shell_panel'):
            self.shell_panel.set_status('已返回实时姿态；检测高亮已隐藏，可重新检查或选择报告姿态。')

    def set_shell_report(self, report):
        """Load matching results and preview their worst pose without moving the robot."""
        sim = self.session.sim
        signature = shell_inspection.model_signature(self.session.values, self.session.parts,
                                                     self.session.servos, self.session.grasp)
        if report.get('model_signature') != signature:
            raise ValueError('检查报告与当前模型不匹配，请重新检查。')
        poses = report.get('poses', [])
        if not poses:
            raise ValueError('检查报告没有可显示的姿态。')
        for pose in poses:
            qpos = np.asarray(pose.get('qpos'), dtype=float)
            if qpos.shape != (sim.model.nq,) or not np.isfinite(qpos).all():
                raise ValueError('检查报告的姿态与当前模型不匹配。')
        index = report.get('summary', {}).get('worst_pose_index', 0)
        if isinstance(index, bool) or not isinstance(index, int) or not 0 <= index < len(poses):
            raise ValueError('检查报告的最严重姿态编号无效。')
        self.pause()
        self._shell_report = deepcopy(report)
        self.shell_panel.set_poses([pose['name'] for pose in poses])
        self.shell_panel.set_report(shell_inspection.format_report(report, self._shell_view['region']))
        self.shell_panel.set_busy(False)
        self._preview_shell_pose(index)

    def _preview_shell_pose(self, index):
        if self._shell_report is None:
            raise ValueError('请先检查当前姿态或扫描动作。')
        self.pause()
        pose = self._shell_report['poses'][index]
        sim = self.session.sim
        data = mujoco.MjData(sim.model)
        data.qpos[:] = pose['qpos']
        mujoco.mj_forward(sim.model, data)
        self._shell_preview_data = data
        self._shell_preview_pose = pose
        self.shell_panel.pose.set(pose['name'])
        self.shell_panel.set_status('检测姿态预览：' + pose['name'] + '。红色为相交，实时仿真姿态保持不变。')
        self._focus_shell_region()
        self._show_frame(self.render_frame())

    def shell_action(self, action):
        try:
            if action in ('check', 'scan'):
                return self._start_shell_check(scan=action == 'scan')
            if action == 'live':
                self._leave_shell_preview()
                self._show_frame(self.render_frame())
                return True
            if action in ('pose', 'worst'):
                if self._shell_report is None:
                    raise ValueError('请先检查当前姿态或扫描动作。')
                names = [pose['name'] for pose in self._shell_report['poses']]
                index = (self._shell_report['summary'].get('worst_pose_index', 0)
                         if action == 'worst' else names.index(self.shell_panel.pose.get()))
                self._preview_shell_pose(index)
                return True
            if action == 'save_report':
                if self._shell_report is None:
                    raise ValueError('请先生成检查报告。')
                target = filedialog.asksaveasfilename(parent=self.root, title='保存外壳检查报告',
                    initialfile='外壳检查报告.json', defaultextension='.json', filetypes=[('检查报告', '*.json')])
                if target:
                    Path(target).write_text(json.dumps(self._shell_report, ensure_ascii=False,
                                                      indent=2, allow_nan=False), encoding='utf-8')
                    self.shell_panel.set_status('检查报告已保存：' + Path(target).name)
                return bool(target)
            if action not in ('scale', 'fit27', 'restore'):
                raise ValueError('未知外壳操作。')
            if not self._require_applied():
                return False
            if self.session.values['overall_height_mm'] > 0:
                raise ValueError('整体页目标高度约束会同时缩放原型机。请先将目标整体高度设为0并应用，再单独调整外壳。')
            self.pause()
            parts = self.parts_panel.get_parts()
            if not any('shell_reference' in part for part in parts):
                raise ValueError('当前模型没有已标记的外壳，请载入外壳检查预设。')
            settings = self.shell_panel.get_settings() if action == 'scale' else self._shell_view | settings_from_parts(parts)
            if action == 'restore':
                settings.update(global_scale=100., head_scale=100., torso_scale=100., legs_scale=100.)
            elif action == 'fit27':
                # Compare both complete silhouettes at the same initial stand pose.
                data = mujoco.MjData(self.session.sim.model)
                data.qpos[:] = self._shell_reference_qpos
                mujoco.mj_forward(self.session.sim.model, data)
                heights = {}
                for kind in ('shell', 'robot'):
                    ids = [gid for gid, info in self._shell_geometry.items() if info['kind'] == kind]
                    low, high = bounds_for_geoms(self.session.sim.model, data, ids)
                    if low is None or high[2] <= low[2]:
                        raise ValueError('无法测量外壳或原型机高度。')
                    heights[kind] = high[2] - low[2]
                settings['global_scale'] *= heights['robot'] / heights['shell']
            resized = scale_parts(parts, **{key: settings[key] for key in (
                'global_scale', 'head_scale', 'torso_scale', 'legs_scale')})
            self.parts_panel.set_parts(resized)
            if not self.apply():
                self.parts_panel.set_parts(parts)
                return False
            self.shell_panel.set_status('外壳比例已应用；原型机尺寸保持不变。请重新检查干涉。')
            return True
        except Exception as exc:
            self.shell_panel.set_status(str(exc))
            messagebox.showerror('外壳操作未完成', str(exc), parent=self.root)
            return False

    def _start_shell_check(self, scan=False):
        if not self._require_applied() or self._shell_pending is not None:
            return False
        if not any(info['kind'] == 'shell' for info in self._shell_geometry.values()):
            raise ValueError('当前模型没有已标记的外壳，请载入外壳检查预设。')
        self.pause()
        self._invalidate_shell_report('正在扫描离散动作姿态…' if scan else '正在检查当前姿态…')
        self._shell_pending = self._shell_job_serial
        token = self._shell_pending
        self.shell_panel.set_busy(True)
        sim = self.session.sim
        qpos = sim.data.qpos.copy()
        self._shell_preview_data = mujoco.MjData(sim.model)
        self._shell_preview_data.qpos[:] = qpos
        mujoco.mj_forward(sim.model, self._shell_preview_data)
        args = (self.project, self._shell_work, deepcopy(self.session.values),
                deepcopy(self.session.colors), deepcopy(self.session.parts),
                deepcopy(self.session.servos), deepcopy(self.session.grasp), qpos)
        posture = MODES[self.mode.get()]
        def worker():
            try:
                result = shell_inspection.run_check(*args, scan=scan, posture=posture)
                self._shell_results.put((token, result, None))
            except Exception as exc:
                self._shell_results.put((token, None, str(exc)))
        threading.Thread(target=worker, name='shell-inspection', daemon=True).start()
        if self._shell_poll_id is not None:
            self.root.after_cancel(self._shell_poll_id)
        self._shell_poll_id = self.root.after(80, self._poll_shell_check)
        return True

    def _poll_shell_check(self):
        self._shell_poll_id = None
        if self.closed:
            return
        while True:
            try:
                token, report, error = self._shell_results.get_nowait()
            except queue.Empty:
                break
            if token != self._shell_pending:
                continue
            self._shell_pending = None
            self.shell_panel.set_busy(False)
            if error:
                self._leave_shell_preview()
                self.shell_panel.set_status('检查失败：' + error)
                self.shell_panel.set_report(error)
            else:
                try:
                    self.set_shell_report(report)
                except Exception as exc:
                    self._leave_shell_preview()
                    self.shell_panel.set_status('报告无法显示：' + str(exc))
        if self._shell_pending is not None:
            self._shell_poll_id = self.root.after(80, self._poll_shell_check)

    def _style_shell_scene(self):
        """Change only the renderer scene; the compiled model remains untouched."""
        scene = self.renderer.scene
        model = self.session.sim.model
        view = self._shell_view
        region = shell_inspection.REGIONS[view['region']]
        highlighted, markers = set(), []
        pose = self._shell_preview_pose
        if pose is not None:
            for pair in pose.get('pairs', []):
                if region is not None and region not in pair.get('regions', []):
                    continue
                if pair.get('status') == 'crossing':
                    highlighted.update((int(pair['a_id']), int(pair['b_id'])))
                    markers.extend((point, (1., .04, .03, 1.)) for point in pair.get('contacts', []))
                elif pair.get('status') == 'near':
                    markers.extend((point, (1., .5, .04, 1.)) for point in pair.get('contacts', []))
            for key, exposure in pose.get('envelope_exposure', {}).items():
                if region is None or region == key:
                    markers.extend((point, (1., .5, .04, 1.)) for point in exposure.get('contacts', []))
        has_shell = any(info['kind'] == 'shell' for info in self._shell_geometry.values())
        for geom in scene.geoms[:scene.ngeom]:
            if geom.objtype != mujoco.mjtObj.mjOBJ_GEOM:
                continue
            gid = int(geom.objid)
            info = self._shell_geometry.get(gid)
            if info is None:
                if has_shell and model.geom_group[gid] == 3 and not view['show_robot']:
                    geom.rgba[3] = 0.
                    geom.transparent = True
                continue
            shell = info['kind'] == 'shell'
            visible = view['enabled'] if shell else view['show_robot']
            if shell and info['layer'] == 'fur' and not view['show_fur']:
                visible = False
            alpha = view['opacity'] if shell and view['mode'] == '半透明' else 1.
            if region is not None and info['region'] != region:
                alpha = min(alpha, .06)
            if gid in highlighted and visible:
                red_alpha = view['opacity'] if shell and view['mode'] == '半透明' else (1. if shell else .9)
                geom.rgba[:] = (1., .04, .03, red_alpha)
            else:
                geom.rgba[3] = alpha if visible else 0.
            geom.transparent = geom.rgba[3] < 1.
        samples = (markers if len(markers) <= 350 else
                   [markers[index] for index in np.linspace(0, len(markers) - 1, 350, dtype=int)])
        for point, color in samples:
            if scene.ngeom >= scene.maxgeom:
                break
            position = np.asarray(point, dtype=float)
            if position.shape != (3,) or not np.isfinite(position).all():
                continue
            marker = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(marker, mujoco.mjtGeom.mjGEOM_SPHERE,
                                np.array([.0015, 0., 0.]), position, np.eye(3).ravel(), np.array(color))
            marker.objtype = mujoco.mjtObj.mjOBJ_UNKNOWN
            marker.objid = -1
            marker.category = mujoco.mjtCatBit.mjCAT_DECOR
            scene.ngeom += 1

    def _show_frame(self, frame):
        width, height = self.viewport.winfo_width(), self.viewport.winfo_height()
        if width < 5 or height < 5:
            return
        picture = Image.fromarray(frame)
        picture.thumbnail((width, height), Image.Resampling.BILINEAR)
        self._photo = ImageTk.PhotoImage(picture, master=self.root)
        self.viewport.configure(image=self._photo)

    def _update_metrics(self):
        sim = self.session.sim
        if sim is None:
            return
        size = self.session.summary['size_mm']
        mass = self.session.summary['mass_g']
        self.overall_info.set(f'高  {size[2]:.1f} mm\n宽  {size[1]:.1f} mm\n前后长  {size[0]:.1f} mm\n\n整体重量  {mass:.1f} g\n驱动舵机  14 个 · 自定义 {len(self.session.servos)} 个')
        self.grasp_panel.set_status(sim.grasp.status)
        payload = f' · 口部负载 {sim.grasp.settings["mass_g"]:g} g' if sim.grasp.held else ''
        self.detail.set(f'整体 高 {size[2]:.1f} × 宽 {size[1]:.1f} × 长 {size[0]:.1f} mm  ·  '
                        f'{mass:.1f} g{payload}  ·  {sim.data.time:.1f} s')

    def _tick(self):
        if self.closed:
            return
        started = time.perf_counter()
        elapsed, self._previous_time = started - self._previous_time, started
        try:
            self.advance(elapsed)
            if self.running:
                self._center_camera()
            self._show_frame(self.render_frame())
            self._update_metrics()
        except Exception as exc:
            self.pause()
            self.state.set('仿真已停止 · 请复位或恢复默认')
            # A persistent renderer error must not reopen a modal every frame.
            if self._render_error != str(exc):
                self._render_error = str(exc)
                messagebox.showerror('仿真提示', str(exc), parent=self.root)
        duration = time.perf_counter() - started
        self._loop_id = self.root.after(max(5, int((1 / 30 - duration) * 1000)), self._tick)

    def _preset_dir(self):
        folder = self.project / 'model_editor' / 'presets'
        folder.mkdir(parents=True, exist_ok=True)
        return folder

    def save(self):
        self.pause()
        try:
            values = self.collect()
            target = filedialog.asksaveasfilename(parent=self.root, title='保存模型参数方案',
                initialdir=str(self._preset_dir()), initialfile='我的鸭子.json',
                defaultextension='.json', filetypes=[('模型参数', '*.json')])
            if target:
                save_preset(Path(target), values, colors=self.appearance_panel.get_colors(), parts=self.parts_panel.get_parts(), servos=self.servo_panel.get_servos(), grasp=self.grasp_panel.get_settings())
                self.state.set('方案已保存：' + Path(target).name)
        except Exception as exc:
            messagebox.showerror('保存失败', str(exc), parent=self.root)

    def load(self):
        self.pause()
        target = filedialog.askopenfilename(parent=self.root, title='打开模型参数方案',
            initialdir=str(self._preset_dir()), filetypes=[('模型参数', '*.json')])
        if not target:
            return
        try:
            values, colors, parts, servos, grasp = load_editor_configuration(Path(target))
            self.set_fields(values)
            self.appearance_panel.set_colors(colors)
            self.parts_panel.set_parts(parts)
            self.servo_panel.set_servos(servos)
            self.grasp_panel.set_settings(grasp)
            if self.apply():
                self.state.set('方案已加载 · 静态预览：' + Path(target).name)
                if parts:
                    self.notebook.select(4)
                if grasp["enabled"]:
                    self.notebook.select(6)
                if any("shell_reference" in part for part in parts):
                    self.notebook.select(7)
        except Exception as exc:
            messagebox.showerror('方案无法打开', str(exc), parent=self.root)

    def export_scene(self):
        self.pause()
        if self.dirty:
            self.state.set('请先应用参数，再导出场景')
            return
        destination = filedialog.askdirectory(parent=self.root, title='选择保存场景的文件夹（将新建子文件夹）',
                                              initialdir=str(self._preset_dir().parent))
        if not destination:
            return
        try:
            import uuid
            target = Path(destination) / ('microduck-' + time.strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:4])
            target.mkdir()
            scene = build_scene(self.project, target, self.session.values, colors=self.session.colors, parts=self.session.parts, servos=self.session.servos, grasp=self.session.grasp)
            save_preset(target / 'parameters.json', self.session.values, colors=self.session.colors, parts=self.session.parts, servos=self.session.servos, grasp=self.session.grasp)
            (target / 'README.txt').write_text(
                'Microduck 自定义仿真场景\n保留该目录；场景使用本机 D 盘项目中的原始资源。\n'
                '重新试走：在模型调节器中点击“打开方案”，选择本目录的 parameters.json。\n'
                '编辑器会根据腿长重新调整足底高度，并处理中文目录。\n'
                f'也可以在 {self.project} 中运行：\n'
                f'.venv\\Scripts\\python.exe -B model_editor\\editor.py --preset "{target / "parameters.json"}" --posture {MODES[self.mode.get()]}\n'
                f'导出的 XML：{scene}\n'
                'XML 供其他工具使用；直接加载时需自行设置初始足底高度。Windows MuJoCo 直接加载 XML 时需要纯英文路径。\n'
                '舵机性能保存于 parameters.json；用本版编辑器打开才能应用 BAM 参数。直接加载 XML 不会自动应用舵机性能。\n'
                '自定义性能沿用原摩擦模型；质量按安装刚体近似分布。没有重新训练运动策略。\n'
                '夹持动作请在本编辑器中运行：XML 含物体和约束，但不包含头颈控制器与物体支座初始化。\n', encoding='utf-8')
            self.state.set('场景已导出：' + str(target))
            messagebox.showinfo('场景已导出', f'已保存到：\n{target}\n\n参数方案可以在本编辑器重新打开。', parent=self.root)
        except Exception as exc:
            messagebox.showerror('导出失败', str(exc), parent=self.root)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self._shell_job_serial += 1
        self._shell_pending = None
        if self._shell_poll_id is not None:
            self.root.after_cancel(self._shell_poll_id)
            self._shell_poll_id = None
        if self._loop_id is not None:
            self.root.after_cancel(self._loop_id)
        if self.renderer is not None:
            self.renderer.close()
        self.session.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description='Microduck 可视化模型调节器')
    parser.add_argument('--project', type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument('--work', type=Path)
    parser.add_argument('--preset', type=Path, help='打开已保存的 JSON 参数方案')
    parser.add_argument('--posture', choices=tuple(MODES.values()), default='tempo')
    args = parser.parse_args()
    root = tk.Tk()
    try:
        values, colors, parts, servos, grasp = load_editor_configuration(args.preset) if args.preset else (None, None, None, None, None)
        app = EditorApp(root, args.project, args.work or args.project / 'model_editor' / 'work',
                        initial_values=values, initial_colors=colors, initial_parts=parts, initial_servos=servos, initial_grasp=grasp, posture=args.posture)
    except Exception as exc:
        root.withdraw()
        messagebox.showerror('模型调节器无法启动', str(exc), parent=root)
        root.destroy()
        return
    root.mainloop()


if __name__ == '__main__':
    main()
