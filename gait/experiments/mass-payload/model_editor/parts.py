"""Fixed accessories in parent-local millimetres, without new joints or controls.

Imported STL is visual geometry only. Its physical model is explicitly a solid
box with the requested XYZ dimensions and mass, including box inertia. Shells
instead use five disjoint walls, leaving the negative-Z side completely open.
"""
from __future__ import annotations

import math
from numbers import Real
from pathlib import Path
import re
import struct
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import mujoco


PARENTS = {'躯干': 'trunk_base', '头部': 'jaw_soft',
           '左大腿': 'upper_leg_left', '右大腿': 'upper_leg_right',
           '左小腿': 'leg', '右小腿': 'leg_2',
           '左脚': 'ankle_left', '右脚': 'ankle_right'}
_KINDS = {'wing': '机翼', 'shell': '开底外壳', 'mesh': 'STL 部件（盒体物理近似）'}
_FIELDS = {'id', 'name', 'kind', 'parent', 'pos_mm', 'rot_deg', 'size_mm', 'mass_g',
           'thickness_mm', 'color', 'collision', 'mesh_file'}
_SHELL_FIELDS = {'shell_region', 'shell_layer', 'shell_reference'}
_SHELL_REFERENCE_FIELDS = {'pos_mm', 'size_mm', 'origin_mm', 'global_scale', 'region_scale'}
_ID = re.compile(r'[0-9a-f]{32}\Z')
_COLOR = re.compile(r'#[0-9a-fA-F]{6}\Z')
_STL_DTYPE = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)),
                       ('attribute', '<u2')])
_MAX_TRIANGLES = 1_000_000


def new_part(kind, side=1, mesh_file=None) -> dict:
    """Make editable defaults; +Y is the robot's left side."""
    if not isinstance(kind, str) or kind not in _KINDS:
        raise ValueError('部件类型必须是 wing、shell 或 mesh。')
    if isinstance(side, bool) or side not in (-1, 1):
        raise ValueError('机翼侧别必须为 1 或 -1。')
    return {'id': uuid.uuid4().hex,
            'name': ('左机翼' if side == 1 else '右机翼') if kind == 'wing' else _KINDS[kind],
            'kind': kind, 'parent': 'trunk_base',
            'pos_mm': [0., side * 55., 0.] if kind == 'wing' else ([-6., 0., 14.] if kind == 'shell' else [0., 0., 0.]),
            'rot_deg': [0., 0., 0.],
            'size_mm': [55., 12., 80.] if kind == 'wing' else ([88., 88., 66.] if kind == 'shell' else [40., 40., 40.]),
            'mass_g': 10. if kind == 'wing' else 20., 'thickness_mm': 2.,
            'color': '#F2C84B' if kind == 'wing' else '#E9E7DB',
            'collision': True, 'mesh_file': str(mesh_file) if mesh_file is not None else ''}


def _number(value, label: str, low: float, high: float) -> float:
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(f'{label}必须为有限数值。')
    value = float(value)
    if not low <= value <= high:
        raise ValueError(f'{label}范围为 {low:g} 至 {high:g}。')
    return value


def _vector(value, label: str, low: float, high: float) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f'{label}必须包含 XYZ 三个数值。')
    return [_number(item, label, low, high) for item in value]


def validate_parts(parts) -> list[dict]:
    """Validate the complete schema without reading files or changing inputs."""
    if parts is None:
        return []
    if not isinstance(parts, list) or len(parts) > 32:
        raise ValueError('附加部件必须为列表，最多 32 个。')
    result = []
    ids = set()
    mouth_anchor_seen = False
    for part in parts:
        if not isinstance(part, dict) or not _FIELDS <= set(part) or set(part) - _FIELDS - {'mouth_tip_fraction'} - _SHELL_FIELDS:
            raise ValueError('部件字段不完整或包含未知字段。')
        identifier = part['id']
        if not isinstance(identifier, str) or not _ID.fullmatch(identifier) or identifier in ids:
            raise ValueError('部件 ID 必须是唯一的 32 位小写十六进制字符串。')
        ids.add(identifier)
        kind = part['kind']
        if not isinstance(kind, str) or kind not in _KINDS:
            raise ValueError('未知部件类型。')
        if not isinstance(part['parent'], str) or part['parent'] not in PARENTS.values():
            raise ValueError('未知部件安装位置。')
        name = part['name']
        if not isinstance(name, str) or not name.strip() or len(name) > 80 or any(ord(c) < 32 for c in name):
            raise ValueError('部件名称须为 1 至 80 个字符，不能包含控制字符。')
        color = part['color']
        if not isinstance(color, str) or not _COLOR.fullmatch(color):
            raise ValueError('部件颜色必须为 #RRGGBB。')
        if type(part['collision']) is not bool:
            raise ValueError('部件碰撞开关必须为布尔值。')
        mesh_file = part['mesh_file']
        if not isinstance(mesh_file, str) or '\x00' in mesh_file:
            raise ValueError('STL 路径必须为有效字符串。')
        if kind == 'mesh' and not mesh_file.strip():
            raise ValueError('STL 部件缺少网格文件。')
        if kind != 'mesh' and mesh_file:
            raise ValueError('内置部件不能设置 STL 文件。')
        normalized = dict(part)
        if set(part) & _SHELL_FIELDS:
            if not _SHELL_FIELDS <= set(part):
                raise ValueError('外壳区域、层和基准必须一起保存。')
            region, layer = part['shell_region'], part['shell_layer']
            if not isinstance(region, str) or region not in ('head', 'torso', 'legs'):
                raise ValueError('未知外壳区域。')
            if not isinstance(layer, str) or layer not in ('surface', 'detail', 'fur'):
                raise ValueError('未知外壳层。')
            reference = part['shell_reference']
            if not isinstance(reference, dict) or set(reference) != _SHELL_REFERENCE_FIELDS:
                raise ValueError('外壳基准字段不完整或包含未知字段。')
            normalized['shell_reference'] = {
                'pos_mm': _vector(reference['pos_mm'], '外壳基准位置 (mm)', -300, 300),
                'size_mm': _vector(reference['size_mm'], '外壳基准尺寸 (mm)', 2, 300),
                'origin_mm': _vector(reference['origin_mm'], '外壳基准原点 (mm)', -math.inf, math.inf),
                'global_scale': _number(reference['global_scale'], '外壳整体比例', 50, 125),
                'region_scale': _number(reference['region_scale'], '外壳区域比例', 50, 150),
            }
        if 'mouth_tip_fraction' in part:
            if kind != 'mesh' or part['parent'] != 'jaw_soft' or mouth_anchor_seen:
                raise ValueError('嘴部夹持点只能由一个头部网格设置。')
            normalized['mouth_tip_fraction'] = _vector(part['mouth_tip_fraction'], '嘴部网格相对夹持点', -.5, .5)
            mouth_anchor_seen = True
        normalized['color'] = color.upper()
        normalized['pos_mm'] = _vector(part['pos_mm'], '部件位置 (mm)', -300, 300)
        normalized['rot_deg'] = _vector(part['rot_deg'], '部件旋转 (°)', -180, 180)
        minimum_mass = 0. if kind == 'mesh' and not part['collision'] else .1
        normalized['mass_g'] = _number(part['mass_g'], '部件质量 (g)', minimum_mass, 500)
        # A fully validated reference can produce up to 300 * 1.25 * 1.5 mm.
        # This exception only applies to tagged visual-only zero-mass meshes;
        # physical parts and all reference dimensions retain their original cap.
        visual_shell = ('shell_reference' in normalized and kind == 'mesh'
                        and not part['collision'] and normalized['mass_g'] == 0.)
        maximum_size = 562.5 if visual_shell else 300.
        normalized['size_mm'] = _vector(part['size_mm'], '部件尺寸 (mm)', 2, maximum_size)
        normalized['thickness_mm'] = _number(part['thickness_mm'], '外壳壁厚 (mm)', .5, 20)
        if kind == 'shell' and normalized['thickness_mm'] >= min(normalized['size_mm']) / 2:
            raise ValueError('外壳壁厚必须小于最小外尺寸的一半。')
        result.append(normalized)
    return result


def _read_stl(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Read bounded binary STL and reject non-finite or non-volumetric geometry."""
    path = Path(path)
    try:
        with path.open('rb') as stream:
            header = stream.read(84)
            if len(header) != 84:
                raise ValueError('STL 文件过短或不是二进制 STL。')
            count = struct.unpack_from('<I', header, 80)[0]
            if not 4 <= count <= _MAX_TRIANGLES:
                raise ValueError('二进制 STL 须包含 4 至 1,000,000 个三角面。')
            raw = stream.read(count * 50 + 1)
            if len(raw) != count * 50:
                raise ValueError('二进制 STL 长度与三角面数量不符。')
    except OSError as error:
        raise ValueError(f'无法读取 STL 文件：{path.name}') from error
    triangles = np.frombuffer(raw, dtype=_STL_DTYPE).copy()
    vertices = triangles['vertices'].astype(float)
    if not np.isfinite(vertices).all():
        raise ValueError('STL 顶点包含非有限数值。')
    low = vertices.min(axis=(0, 1))
    high = vertices.max(axis=(0, 1))
    extent = high - low
    if (extent <= 0).any():
        raise ValueError('STL 必须是 XYZ 三个方向都有尺寸的立体网格。')
    points = ((vertices - (low + high) / 2) / extent).reshape(-1, 3)
    points -= points.mean(axis=0)
    covariance = points.T @ points / len(points)
    if np.linalg.eigvalsh(covariance)[0] <= 1e-12:
        raise ValueError('STL 顶点共面或退化，无法作为立体部件导入。')
    faces = points.reshape(-1, 3, 3)
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    if not (np.linalg.norm(normals, axis=1) > 1e-12).any():
        raise ValueError('STL 三角面全部退化，无法作为立体部件导入。')
    return triangles, low, high


def stl_size_mm(path, unit='m') -> list[float]:
    """Report STL bounds in mm using the explicitly selected source unit."""
    if unit not in ('m', 'mm'):
        raise ValueError('STL 源单位必须为 m 或 mm。')
    _, low, high = _read_stl(Path(path))
    return ((high - low) * (1000 if unit == 'm' else 1)).tolist()


def _format(values) -> str:
    return ' '.join(f'{float(value):.16g}' for value in values)


def _quaternion(degrees) -> list[float]:
    # Intrinsic local XYZ rotations, independent of the model compiler's angle
    # setting. Equivalent to the MJCF default lowercase xyz Euler sequence.
    x, y, z = np.radians(degrees) / 2
    cx, cy, cz = math.cos(x), math.cos(y), math.cos(z)
    sx, sy, sz = math.sin(x), math.sin(y), math.sin(z)
    return [cx * cy * cz - sx * sy * sz, sx * cy * cz + cx * sy * sz,
            cx * sy * cz - sx * cy * sz, cx * cy * sz + sx * sy * cz]


def _shell_walls(dimensions, thickness):
    x, y, z = dimensions
    t = thickness
    # Top occupies full XY; X walls stop below top; Y walls also stop at X
    # walls. Shared faces touch, but their volumes never overlap.
    return [('top', [x, y, t], [0, 0, (z - t) / 2]),
            ('front', [t, y, z - t], [(x - t) / 2, 0, -t / 2]),
            ('back', [t, y, z - t], [-(x - t) / 2, 0, -t / 2]),
            ('left', [x - 2 * t, t, z - t], [0, (y - t) / 2, -t / 2]),
            ('right', [x - 2 * t, t, z - t], [0, -(y - t) / 2, -t / 2])]


def add_parts(robot: ET.Element, output_dir: Path, parts, friction=1.0) -> None:
    """Append accessories after core scaling; original bodies remain untouched."""
    parts = validate_parts(parts)
    friction = _number(friction, '滑动摩擦', 0, 3)
    if not parts:
        return
    output_dir = Path(output_dir).resolve()
    bodies = {body.get('name'): body for body in robot.iter('body')}
    names = {element.get('name') for element in robot.iter() if element.get('name')}
    for part in parts:
        if part['parent'] not in bodies:
            raise ValueError(f'原始模型缺少安装位置：{part["parent"]}')
        prefix = 'editor_part_' + part['id']
        if any(name == prefix or name.startswith(prefix + '_') for name in names):
            raise ValueError('模型中已有相同 ID 的部件。')

    mouth_site = robot.find(".//site[@name='mouth_tip']")
    if any('mouth_tip_fraction' in p for p in parts) and mouth_site is None:
        raise ValueError('原始模型缺少嘴部夹持点。')
    pending_mouth = None
    pending_bodies = []
    pending_meshes = []
    # Stage XML first. Invalid later mesh inputs do not partially mutate robot.
    for part in parts:
        prefix = 'editor_part_' + part['id']
        rgba = _format([int(part['color'][i:i + 2], 16) / 255 for i in (1, 3, 5)] + [1])
        body = ET.Element('body', name=prefix, pos=_format(np.array(part['pos_mm']) / 1000),
                          quat=_format(_quaternion(part['rot_deg'])))
        dimensions = np.array(part['size_mm']) / 1000
        mass = part['mass_g'] / 1000
        kind = part['kind']
        if 'mouth_tip_fraction' in part:
            q = np.array(_quaternion(part['rot_deg']))
            rotation = np.zeros(9); mujoco.mju_quat2Mat(rotation, q)
            point = np.array(part['pos_mm'])/1000 + rotation.reshape(3,3) @ (np.array(part['mouth_tip_fraction'])*dimensions)
            old_q = np.fromstring(mouth_site.get('quat', '1 0 0 0'), sep=' ')
            tip_q = np.zeros(4); mujoco.mju_mulQuat(tip_q, q, old_q)
            pending_mouth = (point, tip_q)

        def geom(role, geom_type, size=None, position=(0, 0, 0), suffix='', weight=0., **extra):
            visual = role == 'visual'
            enabled = not visual and part['collision']
            attrs = {'name': prefix + '_' + role + suffix, 'type': geom_type,
                     'pos': _format(position), 'group': '2' if visual else '3',
                     'mass': f'{weight:.16g}', 'contype': '1' if enabled else '0',
                     'conaffinity': '1' if enabled else '0', 'rgba': rgba,
                     'friction': _format([friction, .005, .0001])}
            if size is not None:
                attrs['size'] = _format(size)
            attrs.update(extra)
            ET.SubElement(body, 'geom', attrs)

        if kind == 'wing':
            geom('visual', 'ellipsoid', dimensions / 2)
            geom('collision', 'ellipsoid', dimensions / 2, weight=mass)
        elif kind == 'shell':
            walls = _shell_walls(dimensions, part['thickness_mm'] / 1000)
            volume = sum(np.prod(size) for _, size, _ in walls)
            for label, size, position in walls:
                geom('visual', 'box', np.array(size) / 2, position, '_' + label)
                geom('collision', 'box', np.array(size) / 2, position, '_' + label,
                     mass * np.prod(size) / volume)
        else:
            source = Path(part['mesh_file']).resolve()
            triangles, low, high = _read_stl(source)
            vertices = (triangles['vertices'].astype(float) - (low + high) / 2) * dimensions / (high - low)
            triangles['vertices'] = vertices
            normals = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
            lengths = np.linalg.norm(normals, axis=1)
            triangles['normal'] = normals / np.where(lengths > 0, lengths, 1)[:, None]
            directory = output_dir / 'parts'
            directory.mkdir(parents=True, exist_ok=True)
            destination = directory / (prefix + '.stl')
            if destination.resolve() == source:
                raise ValueError('生成的 STL 路径不能覆盖源文件，请选择另一个生成目录。')
            destination.write_bytes(b'Microduck editor fixed accessory; visual mesh'.ljust(80, b' ')
                                    + struct.pack('<I', len(triangles)) + triangles.tobytes())
            pending_meshes.append(ET.Element('mesh', name=prefix + '_mesh', file=str(destination)))
            geom('visual', 'mesh', mesh=prefix + '_mesh')
            geom('collision', 'box', dimensions / 2, weight=mass)
        pending_bodies.append((bodies[part['parent']], body))
    if pending_meshes:
        asset = robot.find('asset')
        if asset is None:
            asset = ET.SubElement(robot, 'asset')
        asset.extend(pending_meshes)
    for parent, body in pending_bodies:
        parent.append(body)
    if pending_mouth is not None:
        mouth_site.set('pos', _format(pending_mouth[0]))
        mouth_site.set('quat', _format(pending_mouth[1]))
