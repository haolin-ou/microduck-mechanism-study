"""Conservative static motor-clearance margin scan; no dynamics claim."""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import numpy as np
import mujoco
import trimesh
from runtime import ReferenceSimulation
from check_clearance import world_mesh, describe_geom


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ratios',default='.75,.76,.78,.79,.80')
    parser.add_argument('--margins-mm',default='1')
    parser.add_argument('--output',type=Path,default=Path(__file__).with_name('fold_clearance_margin_refinement.json'))
    args=parser.parse_args()
    ratios=[float(x) for x in args.ratios.split(',')]
    margins=[float(x) for x in args.margins_mm.split(',')]
    if any(not 0<=r<=1 for r in ratios) or any(not np.isfinite(m) or m<=0 for m in margins):raise ValueError('Invalid ratio or margin')
    sim=ReferenceSimulation();m,d=sim.model,sim.data
    start=sim.policy.default_pose.copy();end=sim.fold_targets.copy();rows=[]
    for ratio in ratios:
        angles=start+ratio*(end-start)
        d.qpos[sim.policy.joint_qpos_indices]=angles;mujoco.mj_forward(m,d)
        parts=[];motors=[]
        for i in range(m.ngeom):
            if m.geom_group[i]!=2 or m.geom_type[i]!=mujoco.mjtGeom.mjGEOM_MESH:continue
            name=m.geom(i).name or '';mesh_name=m.mesh(int(m.geom_dataid[i])).name or ''
            if name.startswith('ref_'):parts.append((i,world_mesh(m,d,i)))
            elif mesh_name=='xl330':motors.append((i,world_mesh(m,d,i)))
        for margin_mm in margins:
            margin=margin_mm/1000;near=[]
            offsets=np.array(list(itertools.product((-margin,margin),repeat=3)))
            for hardware_id,hardware in motors:
                hull=hardware.convex_hull
                padded=trimesh.convex.convex_hull((hull.vertices[:,None,:]+offsets[None,:,:]).reshape(-1,3))
                for part_id,part in parts:
                    if m.geom_bodyid[part_id]==m.geom_bodyid[hardware_id]:continue
                    if np.any(part.bounds[1]<=padded.bounds[0]) or np.any(padded.bounds[1]<=part.bounds[0]):continue
                    hit=trimesh.boolean.intersection([part,padded],engine='manifold')
                    volume=float(abs(hit.volume)*1e9)
                    if volume>.01:
                        near.append(dict(part=describe_geom(m,part_id,part),hardware=describe_geom(m,hardware_id,hardware),expanded_envelope_intersection_mm3=volume))
            rows.append(dict(ratio=ratio,margin_mm=margin_mm,joint_targets_rad=dict(zip(sim.joint_names,map(float,angles))),violations=near))
            print(ratio,margin_mm,[(p['part']['geom_label'],p['hardware']['body_name'],round(p['expanded_envelope_intersection_mm3'],3)) for p in near],flush=True)
    report=dict(method='XL330 visual convex hull expanded by world-axis cube +/- margin, then CAD Boolean. Envelope contains Euclidean margin ball; no overlap is a conservative clearance lower bound up to Boolean tolerance (0.01 mm3). Same-body pairs excluded; all cross-body new part / XL330 pairs included.',
                limitation='Sampled static motor clearance only; bearings/electronics must separately pass check_clearance.py. Does not check gravity, motion tracking error, parts against parts, cables or fasteners.',
                model_mass_kg=float(m.body_mass.sum()),robot_xml_sha256=hashlib.sha256((sim.scene.parent/'robot.xml').read_bytes()).hexdigest(),results=rows)
    args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8');print(args.output)


if __name__=='__main__':main()
