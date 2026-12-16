"""Named paint regions, independent of geometry and physical properties."""
from copy import deepcopy
from dataclasses import dataclass
import re
from typing import Mapping


@dataclass(frozen=True)
class ColorGroup:
    key: str
    label: str
    sample: str
    materials: tuple[str, ...]


COLOR_GROUPS = (
    ColorGroup('head', '头顶外壳', '#D9D9D6', ('top_head_shell_material',)),
    ColorGroup('torso', '躯干外壳', '#D9D9D6', ('left_shell_material', 'right_shell_material')),
    ColorGroup('legs', '腿部结构', '#ACA39A', ('upper_leg_left_material', 'upper_leg_right_material',
               'leg_material', 'hip_l_material', 'upper_leg_rigidity_plate_material')),
    ColorGroup('feet', '脚掌与脚踝', '#FF671F', ('foot_left_material', 'foot_right_material',
               'ankle_left_material', 'ankle_right_material', 'sole_left_material', 'sole_right_material')),
    ColorGroup('mouth', '嘴部与下颌', '#FF671F', ('jaw_material', 'bottom_head_shell_material',
               'jaw_soft_material', 'soft_mouth_top_material')),
    ColorGroup('eyes', '眼圈', '#F4AF23', ('noenoeil_material',)),
)


def validate_colors(colors=None) -> dict[str, str]:
    if colors is None:
        return {}
    if not isinstance(colors, Mapping):
        raise ValueError('配色必须是部位与颜色的键值对象。')
    known = {group.key for group in COLOR_GROUPS}
    result = {}
    for key, value in colors.items():
        if key not in known:
            raise ValueError(f'未知配色部位：{key}')
        if not isinstance(value, str) or re.fullmatch(r'#[0-9a-fA-F]{6}', value) is None:
            raise ValueError('颜色必须是 #RRGGBB 格式，例如 #FF8800。')
        result[key] = value.upper()
    return result


def apply_colors(robot, colors):
    colors = validate_colors(colors)
    asset = robot.find('asset')
    materials = {item.get('name'): item for item in asset.findall('material')}
    for group in COLOR_GROUPS:
        if group.key not in colors:
            continue
        color = colors[group.key]
        rgba = ' '.join(f'{int(color[i:i+2], 16) / 255:.9g}' for i in (1, 3, 5)) + ' 1'
        for name in group.materials:
            if name not in materials:
                raise ValueError(f'原始模型缺少配色材质：{name}')
            painted = deepcopy(materials[name])
            painted_name = 'editor_paint_' + name
            painted.set('name', painted_name)
            painted.set('rgba', rgba)
            asset.append(painted)
            for geom in robot.findall('.//worldbody//geom'):
                if geom.get('class') == 'visual' and geom.get('material') == name:
                    geom.set('material', painted_name)
                    geom.attrib.pop('rgba', None)
