"""Read-only CAD clearance checks for new parts versus retained hardware.

Uses visual solids in compiled MuJoCo geom frames, not collision envelopes.
Never rebuilds or modifies the scene. Sampled poses cannot certify swept motion.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import mujoco
import numpy as np
import trimesh
from runtime import DEFAULT_SCENE, ReferenceSimulation

FOCUS_PARTS = {'ref_torso_shell', 'ref_foot_cap_left', 'ref_foot_cap_right',
               'ref_shin_arc_left', 'ref_shin_arc_right'}
HARDWARE_TOKENS = ('xl330', 'np_f970', 'battery', 'bearing', 'pcb')


def world_mesh(model, data, geom_id):
    """Compiled geom frames already include MuJoCo mesh recentering."""
    mesh_id = int(model.geom_dataid[geom_id])
    first, count = int(model.mesh_vertadr[mesh_id]), int(model.mesh_vertnum[mesh_id])
    face_first = int(model.mesh_faceadr[mesh_id])
    face_count = int(model.mesh_facenum[mesh_id])
    vertices = model.mesh_vert[first:first + count]
    vertices = vertices @ data.geom_xmat[geom_id].reshape(3, 3).T + data.geom_xpos[geom_id]
    mesh = trimesh.Trimesh(vertices, model.mesh_face[face_first:face_first + face_count], process=True)
    mesh.fix_normals()
    return mesh


def describe_geom(model, geom_id, mesh):
    name = model.geom(geom_id).name or None
    body_id = int(model.geom_bodyid[geom_id])
    return dict(geom_id=geom_id, geom_name=name,
                geom_label=name or f'unnamed_geom_{geom_id}',
                mesh_name=model.mesh(int(model.geom_dataid[geom_id])).name,
                body_id=body_id, body_name=model.body(body_id).name,
                world_aabb_m=mesh.bounds.tolist(), watertight=bool(mesh.is_watertight),
                volume_mm3=float(abs(mesh.volume) * 1e9))


def check(sim, all_parts=False, tolerance_mm3=1.):
    if not np.isfinite(tolerance_mm3) or tolerance_mm3 < 0:
        raise ValueError('tolerance_mm3 must be finite and nonnegative')
    model, data = sim.model, sim.data
    parts, hardware = [], []
    for geom_id in range(model.ngeom):
        if model.geom_group[geom_id] != 2 or model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        name = model.geom(geom_id).name or ''
        mesh_name = model.mesh(int(model.geom_dataid[geom_id])).name or ''
        target = None
        if name.startswith('ref_') and (all_parts or name in FOCUS_PARTS):
            target = parts
        elif not name.startswith('ref_') and any(token in mesh_name for token in HARDWARE_TOKENS):
            target = hardware
        if target is not None:
            mesh = world_mesh(model, data, geom_id)
            target.append((mesh, describe_geom(model, geom_id, mesh)))
    if not parts or not hardware:
        raise ValueError('Scene has no matching new parts or retained hardware')
    pairs, separated, unknown = [], 0, 0
    for part, part_info in parts:
        for component, hardware_info in hardware:
            lo = np.maximum(part.bounds[0], component.bounds[0])
            hi = np.minimum(part.bounds[1], component.bounds[1])
            if np.any(hi <= lo):
                separated += 1
                continue
            pair = dict(part=part_info, hardware=hardware_info,
                        aabb_overlap_mm3=float(np.prod(hi - lo) * 1e9))
            if not part.is_volume or not component.is_volume:
                pair.update(status='unknown_invalid_solid', intersection_mm3=None)
                unknown += 1
            else:
                try:
                    intersection = trimesh.boolean.intersection([part, component], engine='manifold')
                    volume = float(abs(intersection.volume) * 1e9)
                    pair.update(status='intersection' if volume > tolerance_mm3 else 'within_tolerance',
                                intersection_mm3=volume,
                                intersection_world_aabb_m=intersection.bounds.tolist() if volume > 0 else None)
                except Exception as error:
                    pair.update(status='unknown_boolean_error', intersection_mm3=None, error=str(error))
                    unknown += 1
            pairs.append(pair)
    intersections = sum(pair['status'] == 'intersection' for pair in pairs)
    return dict(scope='all new visual parts' if all_parts else sorted(FOCUS_PARTS),
                method='Watertight visual CAD Boolean intersection in current world pose; collision proxies are not used.',
                limitation='Only sampled pose; no certification of swept-joint clearance, tolerances, fasteners, cables or assembly access.',
                time_s=float(data.time), qpos=data.qpos.tolist(), tolerance_mm3=tolerance_mm3,
                parts=[info for _, info in parts], hardware=[info for _, info in hardware],
                pairs_with_overlapping_aabb=pairs, aabb_separated_pairs=separated,
                intersection_count=intersections, unknown_pairs=unknown,
                passed=intersections == 0 and unknown == 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, default=DEFAULT_SCENE)
    parser.add_argument('--output', type=Path, help='Optional JSON report; stdout is always written.')
    parser.add_argument('--all-parts', action='store_true')
    parser.add_argument('--pose', choices=['reset', 'settled', 'folded'], default='reset')
    parser.add_argument('--tolerance-mm3', type=float, default=1.)
    args = parser.parse_args()
    scene_bytes = args.scene.read_bytes()
    sim = ReferenceSimulation(scene=args.scene)
    if args.pose in ('settled', 'folded'):
        for _ in range(round(2. / sim.control_dt)):
            sim.step()
    if args.pose == 'folded':
        sim.toggle_fold()
        for _ in range(round(5. / sim.control_dt)):
            sim.step()
    result = check(sim, args.all_parts, args.tolerance_mm3)
    result.update(scene=str(args.scene.resolve()), pose=args.pose,
                  scene_sha256=hashlib.sha256(scene_bytes).hexdigest(),
                  scene_xml_unchanged_during_check=scene_bytes == args.scene.read_bytes())
    if not result['scene_xml_unchanged_during_check']:
        result['passed'] = False
    serialized = json.dumps(result, indent=2) + '\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(serialized, encoding='utf-8')
    print(serialized, end='')
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
