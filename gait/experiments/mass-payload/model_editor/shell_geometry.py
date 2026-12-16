"""Proportion-only shell edits and read-only world geometry queries.

Only explicitly tagged shell parts are resized. References are immutable and use
millimetres in the attachment frame; robot parameters are never accepted here.
"""
from copy import deepcopy
from numbers import Integral
import re

import mujoco
import numpy as np

from parts import _number, validate_parts


_PARENT_REGIONS = {'trunk_base': 'torso', 'jaw_soft': 'head',
                   'ankle_left': 'legs', 'ankle_right': 'legs'}
_VISUAL_NAME = re.compile(r'editor_part_([0-9a-f]{32})_visual(?:_.*)?\Z')


def decorate_parts(parts, model, data):
    """Tag a caller-identified shell preset at its forwarded reference pose.

The caller must supply only the known shell parts, never arbitrary accessories.
Existing references survive repeated decoration, including after resizing.
"""
    validate_parts(parts)
    result = deepcopy(parts or [])
    for part in result:
        if 'shell_reference' in part:
            continue
        parent = part['parent']
        if parent not in _PARENT_REGIONS:
            raise ValueError('外壳安装位置必须为头部、躯干或脚部。')
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, parent)
        if bid < 0:
            raise ValueError(f'原型机缺少外壳安装位置：{parent}')
        rotation = np.asarray(data.xmat[bid]).reshape(3, 3)
        origin = -(rotation.T @ data.xpos[bid]) * 1000
        part['shell_region'] = _PARENT_REGIONS[parent]
        part['shell_layer'] = 'fur' if '纤维' in part['name'] else 'surface'
        part['shell_reference'] = dict(pos_mm=list(part['pos_mm']), size_mm=list(part['size_mm']),
                                       origin_mm=origin.tolist(), global_scale=100., region_scale=100.)
    validate_parts(result)
    return result


def scale_parts(parts, global_scale=100., head_scale=100., torso_scale=100., legs_scale=100.):
    """Return absolute shell proportions, preserving every untagged part.

Global scaling is about the reference world's origin; each regional factor is
about its attachment. Rotations, mass, mesh source and mouth anchor stay intact.
"""
    global_scale = _number(global_scale, '外壳整体比例', 50, 125)
    regional = {region: _number(value, '外壳区域比例', 50, 150)
                for region, value in (('head', head_scale), ('torso', torso_scale), ('legs', legs_scale))}
    validate_parts(parts)
    result = deepcopy(parts or [])
    factor = global_scale / 100
    for part in result:
        if 'shell_reference' not in part:
            continue
        reference = part['shell_reference']
        regional_scale = regional[part['shell_region']]
        combined = factor * regional_scale / 100
        part['pos_mm'] = (combined * np.array(reference['pos_mm'])
                          + (1 - factor) * np.array(reference['origin_mm'])).tolist()
        part['size_mm'] = (combined * np.array(reference['size_mm'])).tolist()
        reference['global_scale'] = global_scale
        reference['region_scale'] = regional_scale
    # Enforce the bounded visual-shell dimensions; never silently clamp.
    validate_parts(result)
    return result


def settings_from_parts(parts):
    """Read saved percentages; missing shell regions retain the 100% default."""
    validated = validate_parts(parts)
    result = dict(global_scale=100., head_scale=100., torso_scale=100., legs_scale=100.)
    found = {}
    for part in validated:
        if 'shell_reference' not in part:
            continue
        reference = part['shell_reference']
        settings = {'global_scale': reference['global_scale'],
                    part['shell_region'] + '_scale': reference['region_scale']}
        for key, value in settings.items():
            if key in found and found[key] != value:
                raise ValueError('同一区域的外壳比例记录不一致。')
            found[key] = value
    result.update(found)
    return result


def shell_geom_info(model, parts):
    """Map compiled shell visual geoms, including multi-wall visual suffixes."""
    tagged = {part['id']: part for part in validate_parts(parts) if 'shell_reference' in part}
    result = {}
    for gid in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ''
        match = _VISUAL_NAME.fullmatch(name)
        if match and match[1] in tagged:
            part = tagged[match[1]]
            result[gid] = dict(region=part['shell_region'], layer=part['shell_layer'], part_id=part['id'])
    return result


def robot_region(model, body_id):
    """Classify an actual body by its ancestry, including neck and hip links."""
    if isinstance(body_id, bool) or not isinstance(body_id, Integral) or not 0 <= body_id < model.nbody:
        raise ValueError('机器人刚体编号无效。')
    while body_id:
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ''
        if name.startswith(('neck', 'head', 'jaw')):
            return 'head'
        if (name in ('leg', 'yaw2roll', 'bearing_roll')
                or name.startswith(('upper_leg_', 'leg_', 'ankle_'))):
            return 'legs'
        body_id = int(model.body_parentid[body_id])
    return 'torso'


def bounds_for_geoms(model, data, geom_ids):
    """Return world AABB bounds in metres, or (None, None) for an empty set.

Mesh bounds use the compiled vertices and the geom's current world transform.
Primitive bounds transform their local conservative box. Infinite planes are
rejected because they cannot contribute a meaningful finite size comparison.
"""
    lows, highs = [], []
    for gid in geom_ids:
        if isinstance(gid, bool) or not isinstance(gid, Integral) or not 0 <= gid < model.ngeom:
            raise ValueError('几何体编号无效。')
        kind = model.geom_type[gid]
        rotation = np.asarray(data.geom_xmat[gid]).reshape(3, 3)
        position = np.asarray(data.geom_xpos[gid])
        if kind == mujoco.mjtGeom.mjGEOM_MESH:
            mid = model.geom_dataid[gid]
            first, count = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
            world = model.mesh_vert[first:first + count] @ rotation.T + position
            low, high = world.min(axis=0), world.max(axis=0)
        else:
            if kind == mujoco.mjtGeom.mjGEOM_PLANE:
                raise ValueError('无限平面不能用于外壳尺寸比较。')
            center = model.geom_aabb[gid, :3]
            half = model.geom_aabb[gid, 3:]
            world_center = position + rotation @ center
            extent = np.abs(rotation) @ half
            low, high = world_center - extent, world_center + extent
        lows.append(low)
        highs.append(high)
    if not lows:
        return None, None
    return np.min(lows, axis=0), np.max(highs, axis=0)
