"""Serializable settings for the mouth payload and neck command experiment."""
from collections.abc import Mapping
from numbers import Real
import math

LIMITS={'mass_g':(1.,200.),'size_mm':(5.,40.),'pick_neck_deg':(-50.,-5.),
        'neck_deg':(-50.,35.),'head_deg':(-45.,45.),'yaw_deg':(-60.,60.),
        'roll_deg':(-15.,15.),'move_seconds':(.5,6.),'walk_speed':(.02,.4)}

def defaults():
    return dict(enabled=False,mass_g=20.,size_mm=18.,pick_neck_deg=-30.,neck_deg=0.,
                head_deg=0.,yaw_deg=0.,roll_deg=0.,move_seconds=2.,stabilize=True,walk_speed=.34)

def validate(settings=None):
    if settings is None:return defaults()
    if not isinstance(settings,Mapping):raise ValueError('夹持设置必须是参数对象。')
    result=defaults()
    if set(settings)-set(result):raise ValueError('夹持设置包含未知参数。')
    result.update(settings)
    for key in ('enabled','stabilize'):
        if not isinstance(result[key],bool):raise ValueError(key+' 必须是开关值。')
    for key,(lo,hi) in LIMITS.items():
        value=result[key]
        if isinstance(value,bool) or not isinstance(value,Real) or not math.isfinite(value) or not lo<=value<=hi:
            raise ValueError(f'{key} 须在 {lo:g}～{hi:g} 范围内。')
        result[key]=float(value)
    return result
