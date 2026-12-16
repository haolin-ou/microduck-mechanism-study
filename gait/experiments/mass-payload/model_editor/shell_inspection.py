"""Offline triangle inspection of a copied model, never altering the live robot."""
from copy import deepcopy
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import uuid

import mujoco
import numpy as np

from shell_geometry import shell_geom_info, robot_region, bounds_for_geoms

REGIONS = {'全身': None, '头部': 'head', '上半身': 'torso', '腿部': 'legs'}
LABELS = {'head': '头部', 'torso': '上半身', 'legs': '腿部'}


def model_signature(values, parts, servos, grasp):
    parts = deepcopy(parts)
    for part in parts:
        source = part.pop('mesh_file', None)
        if part.get('kind') == 'mesh' and source:
            part['mesh_content_sha256'] = hashlib.sha256(Path(source).read_bytes()).hexdigest()
    blob = json.dumps([values, parts, servos, grasp], ensure_ascii=False, sort_keys=True, allow_nan=False)
    return hashlib.sha256(blob.encode('utf-8')).hexdigest()


def geometry_map(model, parts):
    shells = shell_geom_info(model, parts)
    part_map = {part['id']: part for part in parts}
    result = {}
    for gid in range(model.ngeom):
        bid = int(model.geom_bodyid[gid])
        body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or ''
        if not bid or model.geom_group[gid] != 2 or body.startswith('editor_grasp_'):
            continue
        if model.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        if gid in shells:
            info = shells[gid]
            result[gid] = dict(id=str(gid), name=part_map[info['part_id']]['name'], kind='shell',
                               parent=part_map[info['part_id']]['parent'], region=info['region'], layer=info['layer'])
        else:
            mid = int(model.geom_dataid[gid])
            mesh_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mid) or str(gid)
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or mesh_name
            result[gid] = dict(id=str(gid), name=body + ' / ' + name, kind='robot',
                               parent=body, region=robot_region(model, bid), layer='surface')
    return result


def export_snapshot(model, parts, poses, output_dir):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    mapping = {gid: info for gid, info in geometry_map(model, parts).items() if info['layer'] != 'fur'}
    arrays = {}
    local = {}
    for gid in mapping:
        mid = int(model.geom_dataid[gid])
        v = model.mesh_vertadr[mid]; n = model.mesh_vertnum[mid]
        f = model.mesh_faceadr[mid]; count = model.mesh_facenum[mid]
        local[gid] = np.array(model.mesh_vert[v:v+n], dtype=float)
        arrays[f'mesh{gid}_f'] = np.array(model.mesh_face[f:f+count], dtype=np.int32)
    exported = []
    data = mujoco.MjData(model)
    for index, pose in enumerate(poses):
        qpos = np.asarray(pose['qpos'], dtype=float)
        if qpos.shape != (model.nq,) or not np.isfinite(qpos).all():
            raise ValueError('检测姿态与模型不匹配。')
        data.qpos[:] = qpos
        mujoco.mj_forward(model, data)
        meshes = []
        for gid, info in mapping.items():
            key = f'pose{index}_mesh{gid}_v'
            arrays[key] = (local[gid] @ data.geom_xmat[gid].reshape(3, 3).T + data.geom_xpos[gid]).astype(np.float32)
            meshes.append(dict(info, vertices=key, faces=f'mesh{gid}_f'))
        exported.append(dict(name=pose['name'], meshes=meshes))
    np.savez_compressed(output_dir/'snapshots.npz', **arrays)
    path = output_dir/'snapshots.json'
    path.write_text(json.dumps(dict(clearance_mm=2., clearance_samples_per_mesh=128,
                                  arrays_file='snapshots.npz', poses=exported), ensure_ascii=False), encoding='utf-8')
    return path


def _pose(name, data, kind):
    return dict(name=name, qpos=data.qpos.tolist(), sample_kind=kind)


def sample_poses(session, qpos, scan):
    sim = session.sim
    model = sim.model
    current = mujoco.MjData(model)
    current.qpos[:] = np.asarray(qpos)
    mujoco.mj_forward(model, current)
    poses = [_pose('当前姿态', current, 'current')]
    warnings = []
    if not scan:
        return poses, warnings
    poses.append(_pose('初始站姿', sim.data, 'reference'))
    reference = sim.data.qpos.copy()
    head_samples = [
        ('低头 · 颈俯仰 −30°', (-30,0,0,0)), ('抬头 · 颈俯仰 +20°', (20,0,0,0)),
        ('头俯仰 −25°', (0,-25,0,0)), ('头俯仰 +25°', (0,25,0,0)),
        ('向左转头 45°', (0,0,45,0)), ('向右转头 45°', (0,0,-45,0)),
        ('向左侧倾 12°', (0,0,0,12)), ('向右侧倾 12°', (0,0,0,-12)),
        ('低头并左转', (-25,-15,40,0)), ('抬头并右转', (15,20,-40,0))]
    joints = [model.joint(name).id for name in ('neck_pitch','head_pitch','head_yaw','head_roll')]
    for name, degrees in head_samples:
        data = mujoco.MjData(model)
        data.qpos[:] = reference
        for jid, angle in zip(joints, degrees):
            address = model.jnt_qposadr[jid]
            target = reference[address] + np.deg2rad(angle)
            if model.jnt_limited[jid]:
                target = np.clip(target, *model.jnt_range[jid])
            data.qpos[address] = target
        mujoco.mj_forward(model, data)
        poses.append(_pose(name, data, 'kinematic_head_offset_clamped_to_joint_limits'))
    for _ in range(100):
        sim.step()
    for step in range(1, 161):
        sim.step((.4,0.,0.))
        if step in (30,45,60,75,90,105,120,135,150,160):
            poses.append(_pose(f'步态采样 {step} / 160', sim.data, 'controller_walking'))
            if sim.uprightness() < .7 and '步态采样出现倾倒，相关姿态仅供几何排查。' not in warnings:
                warnings.append('步态采样出现倾倒，相关姿态仅供几何排查。')
    if session.grasp['enabled']:
        sim.reset()
        sim.grasp.pickup()
        for step in range(1, 501):
            sim.step()
            if step in (100,200,300,400,500):
                poses.append(_pose(f'嘴部夹取动作 {step} / 500', sim.data, 'controller_grasp'))
        if not sim.grasp.held:
            warnings.append('夹持动作未成功抓住目标；记录的是当次实际动作姿态。')
    return poses, warnings


def _blender():
    choices = [os.environ.get('BLENDER_EXECUTABLE'), shutil.which('blender'), 'E:/blender.exe']
    for choice in choices:
        if choice and Path(choice).is_file():
            return str(Path(choice).resolve())
    raise FileNotFoundError('找不到 Blender，请安装或设置 BLENDER_EXECUTABLE 后再运行网格检查。')


def run_check(project, work, values, colors, parts, servos, grasp, qpos, scan=False, posture='tempo'):
    from runtime import EditorSession
    output_dir = Path(work)/('shell-check-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    output_dir.mkdir(parents=True, exist_ok=True)
    session = EditorSession(Path(project), output_dir/'runtime')
    try:
        sim = session.apply(values, posture=posture, colors=colors, parts=parts, servos=servos, grasp=grasp)
        if np.asarray(qpos).shape != (sim.model.nq,):
            raise ValueError('当前姿态和检测模型不匹配，请重新应用模型再检查。')
        mapping = geometry_map(sim.model, parts)
        shell_ids = [gid for gid, info in mapping.items() if info['kind']=='shell']
        robot_ids = [gid for gid, info in mapping.items() if info['kind']=='robot']
        if not shell_ids:
            raise ValueError('当前模型没有已标记的外壳，请载入外壳检查预设。')
        dimensions = {}
        for name, ids in (('robot',robot_ids),('shell',shell_ids)):
            low, high = bounds_for_geoms(sim.model, sim.data, ids)
            dimensions[name+'_size_mm'] = ((high-low)*1000).tolist()
        poses, warnings = sample_poses(session, qpos, scan)
        checked = set(mapping)
        for gid in range(sim.model.ngeom):
            body = sim.model.body(int(sim.model.geom_bodyid[gid])).name
            if (sim.model.geom_bodyid[gid] and sim.model.geom_group[gid]==2 and gid not in checked
                    and not body.startswith('editor_grasp_')):
                warnings.append('存在未检查的非网格可视零件：'+(sim.model.geom(gid).name or body))
        path = export_snapshot(sim.model, parts, poses, output_dir)
    finally:
        session.close()
    report_path = output_dir/'report.json'
    command = [_blender(),'--background','--factory-startup','--disable-autoexec','--python-exit-code','1',
               '--python',str(Path(__file__).with_name('shell_collision.py')),'--',str(path),str(report_path)]
    with (output_dir/'blender.log').open('w',encoding='utf-8') as log:
        result = subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=240,
                                creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    if result.returncode != 0 or not report_path.exists():
        raise RuntimeError('网格检查失败，日志：'+str(output_dir/'blender.log'))
    report = json.loads(report_path.read_text(encoding='utf-8'))
    for item, pose in zip(report['poses'],poses):
        item.update(qpos=pose['qpos'], sample_kind=pose['sample_kind'])
    report.update(dimensions=dimensions, warnings=warnings,
                  model_signature=model_signature(values,parts,servos,grasp),
                  generated_at=datetime.now().isoformat(timespec='seconds'),
                  source_snapshot=str(path), report_path=str(report_path))
    report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    return report


def format_report(report, region='全身'):
    selected = REGIONS.get(region,region)
    summary = report['summary']
    poses = report['poses']
    pairs = [pair for pose in poses for pair in pose['pairs'] if selected is None or selected in pair['regions']]
    crossing = [pair for pair in pairs if pair['status']=='crossing']
    near = [pair for pair in pairs if pair['status']=='near']
    lines = [f"已检查 {len(poses)} 个离散姿态。", f'相交记录（含跨姿态重复）：{len(crossing)}；采样近距 ≤2 mm：{len(near)}。']
    if not crossing:
        lines.append('这些采样姿态未发现面片相交；不等于装得进去或全程无干涉。')
    else:
        lines.append('存在面片穿插，需要调整外壳空间或开口。')
    for key,label in LABELS.items():
        if selected is not None and key != selected:
            continue
        regional = [p for p in crossing if key in p['regions']]
        exposure = [pose.get('envelope_exposure',{}).get(key,{}) for pose in poses]
        available = [e for e in exposure if e.get('status') in ('exposed','no_sample_exposure') and e.get('max_excess_mm') is not None]
        if not available:
            exposure_text = '无法评估外露（缺少该区域外壳或有效采样）'
        else:
            maximum = max(e['max_excess_mm'] for e in available)
            exposure_text = f'采样最大外露 {maximum:.1f} mm'
            if len(available) != len(exposure):
                exposure_text += f'（仅 {len(available)}/{len(exposure)} 个姿态可评估）'
        lines.append(f'{label}：{len(regional)} 条相交记录；{exposure_text}。')
    lines.append('最严重姿态：'+poses[summary.get('worst_pose_index',0)]['name'])
    seen=set()
    for pair in crossing:
        key=(pair['a_name'],pair['b_name'])
        if key in seen:
            continue
        seen.add(key)
        lines.append('• '+' ↔ '.join(key))
        if len(seen)>=8:
            break
    lines.extend(report.get('warnings',[]))
    lines.extend(['记录跨姿态重复计数。红色：面片相交；橙色：近距或外露采样点。',
                  '外露按全部外壳区域包围盒并集抽样；盒内不代表完整包覆。近距数值是抽样上界。',
                  '不含毛发、同安装点的装饰层互相重叠；不含壁厚、软料压缩、制造公差和姿态间连续扫掠。'])
    return '\n'.join(lines)
