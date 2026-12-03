from pathlib import Path
import json,sys,collections,hashlib
import numpy as np
import mujoco,trimesh,manifold3d
ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT/'reference_robot'))
from check_clearance import world_mesh
OUT=Path('D:/Microduck/designs/mechanical_robot')
SOURCE=Path('D:/Microduck/vendor/microduck_rl/src/mjlab_microduck/robot/microduck')
manifest=json.loads((OUT/'mechanical_changes.json').read_text())
parts=json.loads((OUT/'parts.json').read_text())
model=mujoco.MjModel.from_xml_path(str(OUT/'scene.xml'))
data=mujoco.MjData(model);data.qpos[:]=manifest['initial_qpos'];mujoco.mj_forward(model,data)
source=mujoco.MjModel.from_xml_path(str(SOURCE/'scene.xml'))
objects=[]
for i in range(model.ngeom):
    if model.geom_group[i] not in (1,2) or model.geom_type[i]!=mujoco.mjtGeom.mjGEOM_MESH:continue
    mesh=world_mesh(model,data,i);name=model.geom(i).name;mid=int(model.geom_dataid[i]);mn=model.mesh(mid).name
    solid=manifold3d.Manifold(manifold3d.Mesh(vert_properties=mesh.vertices.astype(np.float32),tri_verts=mesh.faces.astype(np.uint32)))
    objects.append(dict(name=name,mesh_name=mn,body=model.body(int(model.geom_bodyid[i])).name,group=int(model.geom_group[i]),hardware=name.startswith('hw_'),motor=mn=='xl330',mesh=mesh,solid=solid))
overlaps=[];unknown=[];bodyobjects=collections.defaultdict(list)
for o in objects:
    if o['group']==2 and not o['hardware']:bodyobjects[o['body']].append(o)
for i,a in enumerate(objects):
    for b in objects[i+1:]:
        if a['hardware'] and b['hardware'] and not (a['motor'] and b['motor']):continue
        same=a['body']==b['body']
        lo=np.maximum(a['mesh'].bounds[0],b['mesh'].bounds[0]);hi=np.minimum(a['mesh'].bounds[1],b['mesh'].bounds[1])
        if np.any(hi<=lo):continue
        if not a['mesh'].is_watertight or not b['mesh'].is_watertight:
            unknown.append([a['name'],b['name']]);continue
        volume=abs(float((a['solid']^b['solid']).volume()))*1e9
        if volume>1:overlaps.append(dict(a=a['name'],b=b['name'],a_body=a['body'],b_body=b['body'],same_body=same,hardware_pair=a['hardware'] or b['hardware'],motor_pair=a['motor'] and b['motor'],volume_mm3=volume))
assembly={}
for body,obs in bodyobjects.items():
    edges=[];distances=[]
    for i,a in enumerate(obs):
        for j,b in enumerate(obs[i+1:],i+1):
            if a['hardware'] and b['hardware']:continue
            dist=float(a['solid'].min_gap(b['solid'],.05))*1000
            distances.append((dist,i,j))
            if dist<.05:edges.append((i,j))
    groups=[{i} for i in range(len(obs))]
    for i,j in edges:
        ga=next(g for g in groups if i in g);gb=next(g for g in groups if j in g)
        if ga is not gb:ga|=gb;groups.remove(gb)
    disconnected=[]
    for g in groups:
        nearest=sorted((v,i,j) for v,i,j in distances if (i in g)!=(j in g))
        disconnected.append(dict(parts=[obs[i]['name'] for i in sorted(g)],nearest_other=None if not nearest else {'gap_mm':nearest[0][0],'a':obs[nearest[0][1]]['name'],'b':obs[nearest[0][2]]['name']}))
    assembly[body]=disconnected
motor_mount_gaps=[]
for a in objects:
    if not a['motor']:continue
    distances=[]
    for b in objects:
        if b['hardware'] or b['group']!=2 or a['body']!=b['body']:continue
        lower=np.linalg.norm(np.maximum(np.maximum(a['mesh'].bounds[0]-b['mesh'].bounds[1],b['mesh'].bounds[0]-a['mesh'].bounds[1]),0))
        if lower>.008:continue
        gap=float(a['solid'].min_gap(b['solid'],.008))*1000
        distances.append((gap,b['name']))
    motor_mount_gaps.append(dict(motor=a['name'],body=a['body'],nearest_structural_parts=sorted(distances)[:2]))
hardware_dims={}
for name in set(o['mesh_name'] for o in objects if o['hardware']):
    a=model.mesh(name).id;b=source.mesh(name).id
    av=model.mesh_vert[int(model.mesh_vertadr[a]):int(model.mesh_vertadr[a]+model.mesh_vertnum[a])]
    bv=source.mesh_vert[int(source.mesh_vertadr[b]):int(source.mesh_vertadr[b]+source.mesh_vertnum[b])]
    hardware_dims[name]=dict(compiled_extents_mm=(np.ptp(av,axis=0)*1000).tolist(),identical_compiled_vertices=bool(av.shape==bv.shape and np.allclose(av,bv,atol=1e-9)))
report=dict(model_sha256=hashlib.sha256((OUT/'robot.xml').read_bytes()).hexdigest(),mass_kg=float(model.body_mass.sum()),component_mass_kg=sum(p['mass_kg'] for p in parts['parts'])+sum(h['mass_kg'] for h in parts['hardware']),minimum_inertia_eigenvalue=float(model.body_inertia[1:].min()),hardware_dimensions=hardware_dims,motor_mount_gaps=motor_mount_gaps,joint_changes=manifest['joint_changes'],standing_mujoco_contacts=int(data.ncon),gravity_bias_at_suspended_root_Nm={model.joint(int(model.actuator_trnid[i,0])).name:float(data.qfrc_bias[int(model.jnt_dofadr[int(model.actuator_trnid[i,0])])]) for i in range(model.nu)},cad_overlaps=sorted(overlaps,key=lambda r:-r['volume_mm3']),unknown_pairs=unknown,assembly_components_at_0_05mm_tolerance=assembly,limitations=['Connectivity covers new structural solids only, using a 0.05 mm touching tolerance; it does not validate fasteners or bearing fits.','Same-body new-to-new intersections may intentionally join parts; adjacent moving-part intersections remain obstructions.','Suspended-root gravity bias is not ground-supported actuator loading.'])
dest=Path(__file__).with_name('review_static.json');dest.write_text(json.dumps(report,indent=2))
print(json.dumps(dict(output=str(dest),model_sha256=report['model_sha256'],mass_kg=report['mass_kg'],component_mass_kg=report['component_mass_kg'],hardware_dimensions=hardware_dims,major_overlaps=[r for r in report['cad_overlaps'] if (r['hardware_pair'] or not r['same_body']) and r['volume_mm3']>10],disconnected_assembly={k:v for k,v in assembly.items() if len(v)>1}),indent=2))


