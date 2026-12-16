"""Manufacturer endpoints at the editor's 7.4 V supply, fitted into BAM.

Source product tables checked 2026-10-13. P gain is a simulation default;
stall torque is not the continuous/rated load. Geometry is reference-only.
"""
import math

KGF_CM_TO_NM = .0980665
CATALOG = {
    '飞特 SC0018-C001 · 7.4 V': {
        'mass_g': 19.5, 'stall_kgcm': 7.5, 'speed_rpm': 70.,
        'size_mm': (13., 29., 29.2), 'rated_kgcm': 2.5,
        'source': 'https://www.feetechrc.com/535111.html',
    },
    '飞特 SC0017-C001 · 7.4 V': {
        'mass_g': 17.7, 'stall_kgcm': 6.2, 'speed_rpm': 95.,
        'size_mm': (12., 29.8, 29.6), 'rated_kgcm': 2.07,
        'source': 'https://www.feetechrc.com/533183.html',
    },
}


def profile_parameters(label):
    spec = CATALOG[label]
    return dict(mass_g=spec['mass_g'], torque_nm=spec['stall_kgcm'] * KGF_CM_TO_NM,
                speed_rpm=spec['speed_rpm'], kp=200.)


def matching_profile(values):
    # Infer from saved numerical data so existing v4 presets remain compatible.
    for label in CATALOG:
        try:
            if all(math.isclose(float(values[key]), value, rel_tol=0., abs_tol=1e-10)
                   for key, value in profile_parameters(label).items()):
                return label
        except (ValueError, TypeError, KeyError):
            pass
    return None


def profile_reference(label):
    spec = CATALOG[label]
    size = ' × '.join(f'{value:g}' for value in spec['size_mm'])
    return (f'厂家参考 @ 7.4 V：质量 {spec["mass_g"]:g} ± 2 g；'
            f'堵转 {spec["stall_kgcm"]:g} kgf·cm；额定 {spec["rated_kgcm"]:g} kgf·cm。\n'
            f'外形 {size} mm（仅供对照）。\n'
            'P=200 为仿真沿用值；空载转速和堵转力矩用于拟合，未做实物标定。')
