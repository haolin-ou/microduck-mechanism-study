"""Generate an independent Microduck MJCF variant from immutable source files.

Geometry controls are density-preserving affine changes about each body's joint
frame. STL vertices, inertials, sensors and child joint anchors are transformed
together. They are simulation experiments, not mechanically constrained CAD.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
import hashlib
import json
import math
from numbers import Real
from pathlib import Path
import struct
from typing import Mapping
import xml.etree.ElementTree as ET

import numpy as np
from appearance import apply_colors, validate_colors
from parts import add_parts, validate_parts
from part_assets import package_parts, resolve_parts
from servos import validate_servos
from overall import apply_overall
from grasp_config import validate as validate_grasp
from grasp import add_grasp


@dataclass(frozen=True)
class Parameter:
    key: str
    label: str
    group: str
    default: float
    minimum: float
    maximum: float
    step: float
    unit: str
    description: str


PARAMETERS = (
    Parameter('overall_height_mm', '目标整体高度', '整体', 0., 0., 800., 1., 'mm',
              '0 为自动；100～800 mm 按初始站姿等比缩放全部部件，宽度和前后长度同步变化。'),
    Parameter('overall_mass_g', '目标整体重量', '整体', 0., 0., 5000., 10., 'g',
              '0 为自动；设置总重量时调整剩余结构质量，保留各舵机质量。'),
    Parameter('leg_scale', '腿部比例', '结构尺寸', 1., .5, 2., .01, '倍',
              '以髋俯仰和膝关节为中心，等比例缩放大腿和小腿（含宽度）；同步移动膝、踝位置，脚掌单独调节。'),
    Parameter('torso_width', '躯干宽度', '结构尺寸', 1., .5, 2., .01, '倍',
              '沿躯干左右方向缩放躯干及连接点，质量与惯量按保持密度计算。'),
    Parameter('torso_depth', '躯干前后长度', '结构尺寸', 1., .5, 2., .01, '倍',
              '沿躯干前后方向缩放躯干及连接点，质量与惯量按保持密度计算。'),
    Parameter('head_scale', '头部大小', '结构尺寸', 1., .5, 2., .01, '倍',
              '以头部侧倾关节为中心缩放头壳、内部部件、碰撞和传感器；颈部长度不变。'),
    Parameter('foot_scale', '脚掌大小', '结构尺寸', 1., .5, 2., .01, '倍',
              '以踝关节为中心缩放整个脚部，包含厚度、碰撞和足底传感器。'),
    Parameter('hip_offset_mm', '两侧髋部外移', '结构尺寸', 0., -30., 30., 1., 'mm',
              '每侧髋关节在躯干宽度变化基础上再外移此距离；负值内收，总间距变化为两倍。'),
    Parameter('torso_mass_scale', '躯干质量倍率', '物理参数', 1., .2, 3., .05, '倍',
              '在尺寸变化后的躯干质量上再乘此倍率，同时缩放躯干惯量；不包含头和腿。'),
    Parameter('torso_com_x_mm', '躯干重心前移', '物理参数', 0., -50., 50., 1., 'mm',
              '在缩放后的躯干局部坐标中移动重心；正值向前，负值向后。'),
    Parameter('torso_com_z_mm', '躯干重心上移', '物理参数', 0., -50., 50., 1., 'mm',
              '在缩放后的躯干局部坐标中移动重心；正值向上，负值向下。'),
    Parameter('friction', '地面接触摩擦', '物理参数', 1., 0., 3., .05, '',
              '同步设置地面和机器人碰撞面的滑动摩擦系数；扭转和滚动摩擦保持原值。'),
)
SCHEMA_VERSION = 5
_RELATIVE_SOURCE = Path('vendor/microduck_rl/src/mjlab_microduck/robot/microduck')
_IDENTITY = np.eye(3)


def defaults() -> dict[str, float]:
    return {p.key: p.default for p in PARAMETERS}


def validate(values: Mapping[str, Real]) -> dict[str, float]:
    if not isinstance(values, Mapping):
        raise ValueError('参数必须是键值对象。')
    known = defaults()
    unknown = set(values) - set(known)
    if unknown:
        raise ValueError(f'未知参数：{", ".join(str(x) for x in unknown)}')
    known.update(values)
    for parameter in PARAMETERS:
        number = known[parameter.key]
        if isinstance(number, bool) or not isinstance(number, Real) or not math.isfinite(number):
            raise ValueError(f'{parameter.label}必须是有限数值。')
        number = float(number)
        if not parameter.minimum <= number <= parameter.maximum:
            raise ValueError(f'{parameter.label}范围为 {parameter.minimum:g} 至 {parameter.maximum:g}。')
        known[parameter.key] = number
    if 0 < known['overall_height_mm'] < 100:
        raise ValueError('目标整体高度须为 0（自动）或 100～800 mm。')
    return known


def save_preset(path: Path, values: Mapping[str, Real], colors=None, parts=None, servos=None, grasp=None) -> None:
    payload = {'schema_version': SCHEMA_VERSION, 'model': 'microduck_groundcontact',
               'parameters': validate(values), 'colors': validate_colors(colors),
               'servos': validate_servos(servos), 'grasp': validate_grasp(grasp), 'parts': package_parts(parts, path)}
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def load_preset(path: Path) -> dict[str, float]:
    return load_design(path)[0]


def load_design(path: Path) -> tuple[dict[str, float], dict[str, str], list[dict]]:
    return load_configuration(path)[:3]


def load_configuration(path: Path):
    return load_editor_configuration(path)[:4]


def load_editor_configuration(path: Path):
    try:
        payload = json.loads(Path(path).read_text(encoding='utf-8'))
    except (UnicodeError, json.JSONDecodeError) as error:
        raise ValueError('参数文件不是有效的 UTF-8 JSON。') from error
    if not isinstance(payload, dict) or type(payload.get('schema_version')) is not int:
        raise ValueError('参数文件缺少有效的版本号。')
    if payload['schema_version'] not in (1, 2, 3, 4, SCHEMA_VERSION):
        raise ValueError(f'不支持参数文件版本 {payload["schema_version"]}。')
    if payload.get('model') != 'microduck_groundcontact':
        raise ValueError('此参数文件不属于 Microduck 地面接触模型。')
    return (validate(payload.get('parameters')), validate_colors(payload.get('colors', {})),
            resolve_parts(payload.get('parts', []), path), validate_servos(payload.get('servos', {})),
            validate_grasp(payload.get('grasp')))


def _vector(element: ET.Element, name: str, default: str = '0 0 0') -> np.ndarray:
    return np.fromstring(element.get(name, default), sep=' ', dtype=float)


def _format(values) -> str:
    return ' '.join(f'{float(value):.16g}' for value in values)


def _rotation(element: ET.Element) -> np.ndarray:
    if any(key in element.attrib for key in ('euler', 'axisangle', 'xyaxes', 'zaxis')):
        raise ValueError('模型包含当前编辑器未支持的旋转表示。')
    q = _vector(element, 'quat', '1 0 0 0')
    q /= np.linalg.norm(q)
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def _transform_inertial(inertial: ET.Element, scale: np.ndarray,
                        mass_multiplier: float, com_shift: np.ndarray) -> None:
    # MJCF inertia is about the COM, so COM shifts do not add a parallel-axis term.
    inertial.set('pos', _format(scale @ _vector(inertial, 'pos') + com_shift))
    if 'fullinertia' in inertial.attrib:
        xx, yy, zz, xy, xz, yz = _vector(inertial, 'fullinertia')
        inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    else:
        rotation = _rotation(inertial)
        inertia = rotation @ np.diag(_vector(inertial, 'diaginertia')) @ rotation.T
    density_mass = float(np.linalg.det(scale)) * mass_multiplier
    second_moment = np.trace(inertia) / 2 * _IDENTITY - inertia
    second_moment = density_mass * scale @ second_moment @ scale.T
    result = np.trace(second_moment) * _IDENTITY - second_moment
    inertial.set('mass', f'{float(inertial.attrib["mass"]) * density_mass:.16g}')
    inertial.set('fullinertia', _format((result[0, 0], result[1, 1], result[2, 2],
                                       result[0, 1], result[0, 2], result[1, 2])))
    inertial.attrib.pop('diaginertia', None)
    inertial.attrib.pop('quat', None)


def _bake_stl(source: Path, destination: Path, transform: np.ndarray) -> None:
    """Bake an affine change in raw mesh coordinates, including normal updates."""
    raw = source.read_bytes()
    if len(raw) < 84:
        raise ValueError(f'STL 文件损坏：{source.name}')
    count = struct.unpack_from('<I', raw, 80)[0]
    if len(raw) != 84 + 50 * count:
        raise ValueError(f'当前编辑器需要二进制 STL：{source.name}')
    dtype = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    triangles = np.frombuffer(raw, dtype=dtype, offset=84).copy()
    vertices = triangles['vertices'].astype(float) @ transform.T
    triangles['vertices'] = vertices
    normals = np.cross(vertices[:, 1] - vertices[:, 0], vertices[:, 2] - vertices[:, 0])
    norms = np.linalg.norm(normals, axis=1)
    normals /= np.where(norms > 0, norms, 1.)[:, None]
    triangles['normal'] = normals
    destination.write_bytes(b'Microduck parameter editor; original source preserved'.ljust(80, b' ')
                            + struct.pack('<I', count) + triangles.tobytes())


def _scale_primitive(element: ET.Element, scale: np.ndarray) -> None:
    kind = element.get('type', 'sphere')
    local = _rotation(element).T @ scale @ _rotation(element)
    if 'fromto' in element.attrib:
        endpoints = _vector(element, 'fromto').reshape(2, 3) @ scale.T
        element.set('fromto', _format(endpoints.ravel()))
    uniform = np.allclose(local, _IDENTITY * local[0, 0], atol=1e-12, rtol=0)
    if uniform:
        if 'size' in element.attrib:
            element.set('size', _format(_vector(element, 'size') * local[0, 0]))
        return
    if not np.allclose(local, np.diag(np.diag(local)), atol=1e-12, rtol=0):
        raise ValueError('非等比缩放会使此碰撞体发生剪切，请保持该方向比例一致。')
    sizes = _vector(element, 'size')
    if kind == 'sphere':
        element.set('type', 'ellipsoid')
        element.set('size', _format(sizes[0] * np.diag(local)))
    elif kind in ('box', 'ellipsoid'):
        element.set('size', _format(sizes * np.diag(local)))
    else:
        raise ValueError(f'当前编辑器不能对 {kind} 碰撞体进行非等比缩放。')


def build_scene(project_root: Path, output_dir: Path, values: Mapping[str, Real], colors=None, parts=None, servos=None, grasp=None) -> Path:
    values = validate(values)
    servos = validate_servos(servos)
    grasp = validate_grasp(grasp)
    colors = validate_colors(colors)
    parts = validate_parts(parts)
    source_dir = (Path(project_root) / _RELATIVE_SOURCE).resolve()
    output_dir = Path(output_dir).resolve()
    if output_dir == source_dir or source_dir in output_dir.parents:
        raise ValueError('生成目录必须位于原始模型文件夹之外。')
    source_robot = source_dir / 'robot_groundcontact.xml'
    source_scene = source_dir / 'scene.xml'
    robot = ET.parse(source_robot).getroot()
    scene = ET.parse(source_scene).getroot()
    geometry_keys = ('leg_scale', 'torso_width', 'torso_depth', 'head_scale', 'foot_scale', 'hip_offset_mm', 'overall_height_mm')
    geometry_changed = any(values[key] != defaults()[key] for key in geometry_keys)
    equalities = robot.findall('equality/*') + scene.findall('equality/*')
    if geometry_changed and equalities:
        raise ValueError('模型含闭环或等式约束，当前尺寸编辑器不能保证这些约束，请先使用原始比例。')
    includes = scene.findall('include')
    if len(includes) != 1 or Path(includes[0].get('file', '')).name != source_robot.name:
        raise ValueError('场景没有引用预期的 robot_groundcontact.xml。')
    compiler = robot.find('compiler')
    if compiler is None:
        raise ValueError('原始模型缺少编译器设置。')
    mesh_dir = (source_dir / compiler.get('meshdir', '')).resolve()
    compiler.set('meshdir', str(mesh_dir))
    asset = robot.find('asset')
    if asset is None:
        raise ValueError('原始模型缺少资源列表。')
    mesh_assets = {}
    for mesh in asset.findall('mesh'):
        name = mesh.get('name') or Path(mesh.attrib['file']).stem
        mesh.set('file', str((mesh_dir / mesh.attrib['file']).resolve()))
        mesh_assets[name] = mesh
    required_bodies = {'trunk_base', 'yaw2roll', 'bearing_roll', 'upper_leg_left', 'upper_leg_right',
                       'leg', 'leg_2', 'ankle_left', 'ankle_right', 'jaw_soft'}
    bodies = list(robot.iter('body'))
    if not required_bodies <= {body.get('name') for body in bodies}:
        raise ValueError('原始机器人结构与当前编辑器不匹配。')
    output_dir.mkdir(parents=True, exist_ok=True)
    generated_mesh_dir = output_dir / 'meshes'
    generated_mesh_dir.mkdir(exist_ok=True)
    variants = {}

    def mesh_variant(mesh_name: str, body_scale: np.ndarray, geom: ET.Element) -> str:
        source_mesh = mesh_assets[mesh_name]
        if any(key in source_mesh.attrib for key in ('refpos', 'refquat')):
            raise ValueError('暂不支持带额外参考坐标变换的网格。')
        rotation = _rotation(geom)
        transform = rotation.T @ body_scale @ rotation
        transform[np.abs(transform) < 1e-12] = 0.
        transform = np.round(transform, 14)
        source_scale = _vector(source_mesh, 'scale', '1 1 1')
        transform = transform @ np.diag(source_scale)
        key = (mesh_name, transform.tobytes())
        if key not in variants:
            digest = hashlib.sha256(mesh_name.encode() + transform.tobytes()).hexdigest()[:16]
            name = f'editor_{mesh_name}_{digest}'
            destination = generated_mesh_dir / f'{name}.stl'
            _bake_stl(Path(source_mesh.attrib['file']), destination, transform)
            variant = deepcopy(source_mesh)
            variant.set('name', name)
            variant.set('file', str(destination))
            variant.attrib.pop('scale', None)
            asset.append(variant)
            variants[key] = name
        return variants[key]

    def body_scale(body: ET.Element) -> np.ndarray:
        name = body.get('name')
        if name == 'trunk_base':
            return np.diag([values['torso_depth'], values['torso_width'], 1.])
        if name in ('upper_leg_left', 'upper_leg_right', 'leg', 'leg_2'):
            return _IDENTITY * values['leg_scale']
        if name in ('ankle_left', 'ankle_right'):
            return _IDENTITY * values['foot_scale']
        if name == 'jaw_soft':
            return _IDENTITY * values['head_scale']
        return _IDENTITY

    for body in bodies:
        scale = body_scale(body)
        changed = not np.array_equal(scale, _IDENTITY)
        name = body.get('name')
        mass_multiplier = values['torso_mass_scale'] if name == 'trunk_base' else 1.
        com_shift = np.array([values['torso_com_x_mm'], 0., values['torso_com_z_mm']]) / 1000 \
            if name == 'trunk_base' else np.zeros(3)
        inertial = body.find('inertial')
        if inertial is not None and (changed or mass_multiplier != 1 or com_shift.any()):
            _transform_inertial(inertial, scale, mass_multiplier, com_shift)
        for child in body:
            if child.tag in ('geom', 'site', 'camera', 'body', 'joint') and changed:
                if 'pos' in child.attrib:
                    child.set('pos', _format(scale @ _vector(child, 'pos')))
                if child.tag == 'geom':
                    if 'mesh' in child.attrib:
                        child.set('mesh', mesh_variant(child.attrib['mesh'], scale, child))
                    else:
                        _scale_primitive(child, scale)
            if child.tag == 'body' and name == 'trunk_base':
                side = {'yaw2roll': 1, 'bearing_roll': -1}.get(child.get('name'), 0)
                if side and values['hip_offset_mm']:
                    child.set('pos', _format(_vector(child, 'pos')
                                            + [0., side * values['hip_offset_mm'] / 1000, 0.]))

    # Matching both surfaces matters: MuJoCo normally combines sliding friction
    # using the larger coefficient, so editing only the sole cannot lower it.
    if values['friction'] != defaults()['friction']:
        for geom in list(robot.findall('.//worldbody//geom')) + list(scene.findall('.//worldbody//geom')):
            if geom.get('class') == 'visual':
                continue
            friction = _vector(geom, 'friction', '1 0.005 0.0001')
            friction[0] = values['friction']
            geom.set('friction', _format(friction))

    apply_colors(robot, colors)
    add_parts(robot, output_dir, parts, friction=values['friction'])
    apply_overall(robot, scene, values, servos)
    add_grasp(robot, scene, grasp)
    ET.SubElement(robot.find('custom'), 'text', name='editor_servo_configuration',
                  data=json.dumps(servos, ensure_ascii=True))
    generated_robot = output_dir / 'robot.xml'
    generated_scene = output_dir / 'scene.xml'
    includes[0].set('file', str(generated_robot))
    ET.indent(robot, space='  ')
    ET.indent(scene, space='  ')
    ET.ElementTree(robot).write(generated_robot, encoding='utf-8', xml_declaration=True)
    ET.ElementTree(scene).write(generated_scene, encoding='utf-8', xml_declaration=True)
    return generated_scene
