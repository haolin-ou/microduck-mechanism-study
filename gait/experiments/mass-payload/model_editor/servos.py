"""Per-joint simulation parameters, preserving the original BAM at defaults."""
from collections.abc import Mapping
from numbers import Real
import math
import numpy as np

# Housing-bearing bodies, not always the child carrying the driven joint.
JOINTS=(
 ('left_hip_yaw','左腿 · 髋旋转','trunk_base'),
 ('left_hip_roll','左腿 · 髋侧摆','yaw2roll'),
 ('left_hip_pitch','左腿 · 髋前后','upper_leg_left'),
 ('left_knee','左腿 · 膝关节','upper_leg_left'),
 ('left_ankle','左腿 · 踝关节','leg'),
 ('neck_pitch','头颈 · 颈俯仰','neck'),
 ('head_pitch','头颈 · 头俯仰','neck'),
 ('head_yaw','头颈 · 头旋转','yaw_roll_motion'),
 ('head_roll','头颈 · 头侧摆','jaw_soft'),
 ('right_hip_yaw','右腿 · 髋旋转','trunk_base'),
 ('right_hip_roll','右腿 · 髋侧摆','bearing_roll'),
 ('right_hip_pitch','右腿 · 髋前后','upper_leg_right'),
 ('right_knee','右腿 · 膝关节','upper_leg_right'),
 ('right_ankle','右腿 · 踝关节','leg_2'),
)
BASE_KT=.36601349688984386
BASE_R=2.8113923539223227
BASE_VIN=7.4
BASE_MASS_G=18.
# Mass bounds include inherited density-scaled values at all editor geometry extremes.
LIMITS={'mass_g':(.001,1_000_000.),'torque_nm':(.02,10.),'speed_rpm':(5.,1000.),'kp':(1.,2000.)}

def default_servo():
    return dict(mass_g=BASE_MASS_G,torque_nm=BASE_VIN*BASE_KT/BASE_R,
                speed_rpm=BASE_VIN/BASE_KT*60/(2*math.pi),kp=200.)

def validate_servos(servos=None):
    if servos is None:return {}
    if not isinstance(servos,Mapping):raise ValueError('舵机设置必须是按关节名称索引的对象。')
    known={x[0] for x in JOINTS};result={}
    for joint,setting in servos.items():
        if joint not in known:raise ValueError('未知舵机关节：'+str(joint))
        if not isinstance(setting,Mapping) or set(setting)!=set(LIMITS):
            raise ValueError('舵机设置需要质量、力矩、转速和增益四项。')
        checked={}
        for key,(lo,hi) in LIMITS.items():
            value=setting[key]
            if isinstance(value,bool) or not isinstance(value,Real) or not math.isfinite(value) or not lo<=value<=hi:
                raise ValueError(f'{joint} 的 {key} 须在 {lo:g}～{hi:g} 范围内。')
            checked[key]=float(value)
        result[joint]=checked
    return result

def body_density_scale(body,values):
    if body=='trunk_base':return values['torso_depth']*values['torso_width']*values['torso_mass_scale']
    if body in ('upper_leg_left','upper_leg_right','leg','leg_2'):return values['leg_scale']**3
    if body=='jaw_soft':return values['head_scale']**3
    return 1.

def motor_masses(values,servos,scale=1.):
    return {joint:servos[joint]['mass_g'] if joint in servos else
            BASE_MASS_G*body_density_scale(body,values)*scale**3
            for joint,_,body in JOINTS}

def redistributed_masses(model,values,servos,scale=1.):
    """Uniform density inside each host body: no invented separate motor COM."""
    baseline=motor_masses(values,{},scale)
    actual=motor_masses(values,servos,scale)
    original=model.body_mass.copy()
    remaining=original.copy();motors=np.zeros_like(original)
    for joint,_,body in JOINTS:
        idx=model.body(body).id
        remaining[idx]-=baseline[joint]/1000
        motors[idx]+=actual[joint]/1000
    # Fixed visual shells may have zero mass; motor hosts still need structure.
    if np.any(remaining[motors>0]<=0) or np.any(remaining<0):
        raise ValueError('舵机参考质量超过安装刚体质量，无法拆分结构质量。')
    target=values['overall_mass_g']/1000
    factor=1.
    if target:
        if target<=motors.sum():
            raise ValueError(f'目标总重量须大于全部舵机质量 {motors.sum()*1000:.1f} g。')
        factor=(target-motors.sum())/remaining.sum()
    return remaining*factor+motors

def configure_motors(sim,servos):
    checked=validate_servos(servos)
    if not checked:return
    bam=sim.bam;act=bam.model.actuator
    kt=np.full(len(bam.act_indexes),float(bam.model.kt.value))
    resistance=np.full_like(kt,float(bam.model.R.value))
    gain=np.full_like(kt,float(act.kp))
    for j,name in enumerate(bam.actuator):
        if str(name) not in checked:continue
        setting=checked[str(name)]
        speed=setting['speed_rpm']*2*math.pi/60
        kt[j]=act.vin/speed
        resistance[j]=act.vin*kt[j]/setting['torque_nm']
        gain[j]=setting['kp']
    bam.model.kt.value=kt
    bam.model.R.value=resistance
    act.kp=gain
    limits=act.vin*kt/resistance
    sim.model.actuator_forcerange[bam.act_indexes,0]=-limits
    sim.model.actuator_forcerange[bam.act_indexes,1]=limits
