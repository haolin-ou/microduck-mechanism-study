"""Checks actual hard-part intersections, including motor-to-motor packing."""
from pathlib import Path
import json,hashlib,sys
import mujoco,numpy as np,trimesh
WORKSPACE=Path(__file__).resolve().parent.parent
if str(WORKSPACE) not in sys.path:sys.path.insert(0,str(WORKSPACE))
from reference_robot.check_clearance import world_mesh


def check(model,data,tolerance_mm3=1.,all_details=False):
    objects=[]
    for gid in range(model.ngeom):
        if int(model.geom_group[gid]) not in (1,2) or model.geom_type[gid]!=mujoco.mjtGeom.mjGEOM_MESH:continue
        mid=int(model.geom_dataid[gid]);meshname=model.mesh(mid).name or '';name=model.geom(gid).name or meshname
        hardware=name.startswith('hw_')
        motor='xl330' in meshname.lower() or 'xl330' in name.lower()
        original=not(name.startswith(('v2_','mech_','ref_')) or meshname.startswith(('v2_','mech_','ref_')))
        mesh=world_mesh(model,data,gid)
        objects.append(dict(id=gid,name=name,mesh_name=meshname,body=model.body(int(model.geom_bodyid[gid])).name,
                            mesh=mesh,hardware=hardware,motor=motor,original=original))
    intersections=[];unknown=[];checked=0
    for i,a in enumerate(objects):
        for b in objects[i+1:]:
            if not ((a['hardware'] and not b['original']) or (b['hardware'] and not a['original']) or (a['motor'] and b['motor']) or (not a['original'] and not b['original'] and a['body']!=b['body'])):continue
            if a['hardware'] and b['hardware'] and not (a['motor'] and b['motor']):continue
            lo=np.maximum(a['mesh'].bounds[0],b['mesh'].bounds[0]);hi=np.minimum(a['mesh'].bounds[1],b['mesh'].bounds[1])
            if np.any(hi<=lo):continue
            pair=dict(a=a['name'],a_body=a['body'],b=b['name'],b_body=b['body'])
            checked+=1
            if not a['mesh'].is_watertight or not b['mesh'].is_watertight:unknown.append(dict(pair,reason='open_mesh'));continue
            try:
                overlap=trimesh.boolean.intersection([a['mesh'],b['mesh']],engine='manifold')
                volume=0.
                if len(overlap.faces):
                    triangles=overlap.triangles-overlap.vertices.mean(0)
                    volume=abs(float(np.einsum('ij,ij->i',triangles[:,0],np.cross(triangles[:,1],triangles[:,2])).sum()/6))*1e9
                if not np.isfinite(volume):
                    unknown.append(dict(pair,reason='non_finite_intersection_volume'));continue
                if volume>tolerance_mm3:
                    intersections.append(dict(pair,intersection_mm3=volume,same_body=a['body']==b['body']))
            except Exception as error:unknown.append(dict(pair,reason=str(error)))
    return dict(passed=not intersections and not unknown,tolerance_mm3=tolerance_mm3,checked_overlapping_aabbs=checked,
                intersections=sorted(intersections,key=lambda p:-p['intersection_mm3']),unknown=unknown,
                limitation='Sampled closed-CAD intersections; bearing/fastener mating and manufacturing tolerances need separate review.')
