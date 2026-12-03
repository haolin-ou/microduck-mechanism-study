"""Static STAND-to-FOLD CAD clearance sweep; never a dynamic motion claim."""
import argparse
import hashlib
import json
from pathlib import Path
import mujoco
import numpy as np
from runtime import ReferenceSimulation
from check_clearance import check


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ratios',default='0,.4,.5,.6,.7,.8,.9,1')
    parser.add_argument('--output',type=Path,default=Path(__file__).with_name('fold_clearance_sweep.json'))
    args=parser.parse_args()
    ratios=[float(x) for x in args.ratios.split(',')]
    if any(not 0<=r<=1 for r in ratios):raise ValueError('Ratios must be between zero and one')
    sim=ReferenceSimulation();m,d=sim.model,sim.data
    start=sim.policy.default_pose.copy();end=sim.fold_targets.copy()
    initial=check(sim,all_parts=True)
    baseline={}
    for p in initial['pairs_with_overlapping_aabb']:
        if p['status']=='intersection' and 'bearing' in p['hardware']['mesh_name']:
            baseline[(p['part']['geom_id'],p['hardware']['geom_id'])]=p['intersection_mm3']
    rows=[]
    for ratio in ratios:
        angles=start+ratio*(end-start)
        d.qpos[sim.policy.joint_qpos_indices]=angles;mujoco.mj_forward(m,d)
        result=check(sim,all_parts=True)
        hits=[];ignored=[]
        for p in result['pairs_with_overlapping_aabb']:
            if p['status']!='intersection':continue
            key=(p['part']['geom_id'],p['hardware']['geom_id'])
            row=dict(part=p['part'],hardware=p['hardware'],intersection_mm3=p['intersection_mm3'])
            if key in baseline and p['intersection_mm3']<=baseline[key]+2.:
                ignored.append(row)
            else:hits.append(row)
        row=dict(ratio=ratio,joint_targets_rad=dict(zip(sim.joint_names,map(float,angles))),
                 new_intersections=hits,ignored_baseline_bearing_intersections=ignored,
                 unknown_pairs=result['unknown_pairs'],static_clearance_passed=not hits and result['unknown_pairs']==0)
        rows.append(row)
        print('ratio',ratio,'new intersections',[(p['part']['geom_label'],p['hardware']['mesh_name'],p['hardware']['body_name'],round(p['intersection_mm3'],3)) for p in hits],flush=True)
    report=dict(method='Static CAD pose interpolation only; no motion or gravity integration. Root held at reset transform.',
                caution='A collision-free final pose does not prove a collision-free swept motion or dynamic folding.',
                model_mass_kg=float(m.body_mass.sum()),
                robot_xml_sha256=hashlib.sha256((sim.scene.parent/'robot.xml').read_bytes()).hexdigest(),
                ignored_baseline_rule='Only preexisting bearing overlaps, with at most 2 mm3 extra volume.',
                source_stand_targets_rad=dict(zip(sim.joint_names,map(float,start))),
                source_fold_targets_rad=dict(zip(sim.joint_names,map(float,end))),results=rows)
    args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    print(args.output)


if __name__=='__main__':main()
