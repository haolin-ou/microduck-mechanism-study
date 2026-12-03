"""Choose and edit each driven joint; retain pending values across selections."""
import tkinter as tk
from tkinter import ttk,messagebox
from servos import JOINTS,LIMITS,default_servo,validate_servos
from servo_catalog import CATALOG,profile_parameters,matching_profile,profile_reference

BODY_LABELS={'trunk_base':'躯干','yaw2roll':'左髋支架','bearing_roll':'右髋支架',
             'upper_leg_left':'左大腿','upper_leg_right':'右大腿','leg':'左小腿',
             'leg_2':'右小腿','neck':'颈部','yaw_roll_motion':'头部旋转支架','jaw_soft':'头部'}

FIELDS=(('mass_g','质量','g'),('torque_nm','零速 / 堵转力矩','N·m'),
        ('speed_rpm','理论空载转速','rpm'),('kp','响应增益 P',''))

class ServoPanel(ttk.Frame):
    def __init__(self,parent,on_change,on_pause,servos=None,*,on_apply=None):
        super().__init__(parent,style='Card.TFrame',padding=12)
        self.on_change=on_change;self.on_pause=on_pause;self.on_apply=on_apply
        self._loading=True
        self.joint=JOINTS[0][0]
        self._raw={}
        self._automatic={name:default_servo() for name,_,_ in JOINTS}
        self.fields={}
        self._displayed={}
        self._shown_raw={}
        self.choice=tk.StringVar()
        self.profile=tk.StringVar(value='继承当前模型')
        self.status=tk.StringVar()
        self.labels={name:f'{i+1:02d}  {label}' for i,(name,label,_) in enumerate(JOINTS)}
        ttk.Label(self,text='选择舵机 / 关节',style='Card.TLabel').pack(anchor='w')
        self.selector=ttk.Combobox(self,textvariable=self.choice,values=list(self.labels.values()),state='readonly',width=31)
        self.selector.pack(fill='x',pady=(7,12))
        self.selector.bind('<<ComboboxSelected>>',self._selected)
        ttk.Label(self,textvariable=self.status,style='Muted.TLabel',wraplength=340).pack(anchor='w',pady=(0,9))
        ttk.Label(self,text='舵机型号 / 参数来源',style='Card.TLabel').pack(anchor='w',pady=(0,7))
        self.profile_box=ttk.Combobox(self,textvariable=self.profile,values=['继承当前模型',*CATALOG,'自定义参数'],state='readonly')
        self.profile_box.pack(fill='x',pady=(0,12))
        self.profile_box.bind('<<ComboboxSelected>>',self._profile_changed)
        self.apply_all_button=ttk.Button(self,text='一键应用全部舵机',style='Primary.TButton',command=self.apply_all,
                                        state='normal' if on_apply is not None else 'disabled')
        self.apply_all_button.pack(fill='x',pady=(0,5))
        ttk.Label(self,text='当前四项参数设置给全部 14 个舵机；立即应用所有待修改参数并重置仿真。',
                  style='Muted.TLabel',wraplength=340).pack(anchor='w',pady=(0,10))
        for key,label,unit in FIELDS:
            row=ttk.Frame(self,style='Card.TFrame');row.pack(fill='x',pady=7)
            ttk.Label(row,text=label,style='Card.TLabel').pack(side='left')
            ttk.Label(row,text=unit,style='Muted.TLabel',width=6).pack(side='right')
            var=tk.StringVar();self.fields[key]=var
            entry=ttk.Entry(row,textvariable=var,width=15,justify='right');entry.pack(side='right',padx=7)
            var.trace_add('write',self._edited)
        ttk.Label(self,text='直接修改任意数值，即转为该关节的自定义设置。',style='Muted.TLabel',wraplength=340).pack(anchor='w',pady=(5,12))
        self.torque_hint=tk.StringVar()
        ttk.Label(self,textvariable=self.torque_hint,style='Muted.TLabel',wraplength=340).pack(anchor='w',pady=(0,12))
        self.profile_info=tk.StringVar()
        ttk.Label(self,textvariable=self.profile_info,style='Muted.TLabel',wraplength=340,justify='left').pack(anchor='w',pady=(0,12))
        ttk.Button(self,text='当前舵机恢复默认',command=self.restore_current).pack(fill='x',pady=4)
        ttk.Button(self,text='全部舵机恢复默认',command=lambda:self.set_servos({},notify=True)).pack(fill='x',pady=4)
        ttk.Separator(self).pack(fill='x',pady=14)
        ttk.Label(self,text='仿真说明：所有型号仍沿用 XL330 · BAM M6 的摩擦模型。堵转力矩不代表持续工作扭矩；未模拟厂家的过载保护与温升。\n质量按对应安装刚体近似分布，会改变整机重量、重心与惯量；外壳模型及关节限位不随型号更换。',style='Muted.TLabel',wraplength=340,justify='left').pack(anchor='w')
        self._loading=False
        self.set_servos(servos or {})

    def _show(self):
        self._loading=True
        try:
            self.choice.set(self.labels[self.joint])
            custom=self.joint in self._raw
            values=self._raw.get(self.joint,self._automatic[self.joint])
            label=matching_profile(values) if custom else None
            self.profile.set((label or '自定义参数') if custom else '继承当前模型')
            self._reference()
            self._shown_raw=values.copy()
            for key,var in self.fields.items():
                try:text=f'{float(values[key]):.8g}'
                except ValueError:text=str(values[key])
                self._displayed[key]=text
                var.set(text)
            body=next(body for name,_,body in JOINTS if name==self.joint)
            self.status.set(f'安装部位：{BODY_LABELS[body]}  ·  '+('自定义' if custom else '自动继承'))
            self._hint()
        finally:self._loading=False

    def _reference(self):
        label=self.profile.get()
        if label in CATALOG:
            self.profile_info.set(profile_reference(label))
        elif label=='继承当前模型':
            self.profile_info.set('XL330 · BAM 仿真基准，非实物额定参数。\nP 为仿真响应增益；可选择飞特型号带入厂家数据。')
        else:
            self.profile_info.set('自定义仿真参数，未对应厂家额定工况。\n选择型号会重新填入该型号的参数。')

    def _hint(self):
        try:
            torque=float(self.fields['torque_nm'].get());rpm=float(self.fields['speed_rpm'].get())
            self.torque_hint.set(f'约 {torque/0.0980665:.2f} kgf·cm；理论 60° 用时 {10/rpm:.3f} s。')
        except (ValueError,ZeroDivisionError):self.torque_hint.set('请输入有效的力矩和转速。')

    def _current_values(self):
        return {key:self._shown_raw[key] if var.get()==self._displayed[key] else var.get()
                for key,var in self.fields.items()}

    def _edited(self,*_args):
        if self._loading:return
        self._raw[self.joint]=self._current_values()
        body=next(body for name,_,body in JOINTS if name==self.joint)
        self.status.set(f'安装部位：{BODY_LABELS[body]}  ·  自定义（待应用）')
        self.profile.set('自定义参数');self._hint();self._reference()
        self.on_pause();self.on_change()

    def _selected(self,_event=None):
        name=next(name for name,label in self.labels.items() if label==self.choice.get())
        self.select_joint(name)

    def select_joint(self,name):
        if name not in self.labels:raise ValueError('未知舵机')
        self.joint=name;self._show()

    def _profile_changed(self,_event=None):
        label=self.profile.get()
        if label=='继承当前模型':self.restore_current()
        elif label in CATALOG:
            self._raw[self.joint]=profile_parameters(label)
            self._show();self.on_pause();self.on_change()
        else:self._edited()

    def get_servos(self):
        try:values={name:{key:float(value) for key,value in settings.items()} for name,settings in self._raw.items()}
        except ValueError as exc:raise ValueError('某个舵机参数不是有效数字，请逐项检查。') from exc
        return validate_servos(values)

    def set_servos(self,servos,notify=False):
        self._raw={name:{key:str(value) for key,value in settings.items()} for name,settings in validate_servos(servos).items()}
        self._show()
        if notify:self.on_pause();self.on_change()

    def set_automatic_masses(self,masses):
        for name,mass in masses.items():self._automatic[name]=default_servo()|{'mass_g':mass}
        self._show()

    def restore_current(self):
        self._raw.pop(self.joint,None);self._show();self.on_pause();self.on_change()

    def apply_all(self):
        if self.on_apply is None or not self.copy_all():return False
        return self.on_apply()

    def copy_all(self):
        try:
            current={key:float(value) for key,value in self._current_values().items()}
            settings=validate_servos({name:current for name,_,_ in JOINTS})
            self.set_servos(settings,notify=True)
            return True
        except ValueError as exc:
            messagebox.showerror('舵机参数无效',str(exc),parent=self)
            return False
