"""Read-only simulation measurement. Outputs diagnostics on D:; never edits controllers."""
from pathlib import Path
import contextlib, io, json, sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import mujoco
import numpy as np
from duck_sim import Simulation, ROOT

def stats(v):
    a=np.asarray(v)
    return dict(mean=float(a.mean()), sd=float(a.std()), min=float(a.min()), max=float(a.max()))

def measure(mode, duration=24.):
    with contextlib.redirect_stdout(io.StringIO()):
        sim=Simulation(posture=mode)
        for _ in range(100): sim.step()
    m,d=sim.model,sim.data
    feet=[m.geom(x+"_foot_collision").id for x in ("left","right")]
    sites=[m.site(x+"_foot").id for x in ("left","right")]
    floor=m.geom("floor").id
    meshes=[]
    for g in range(m.ngeom):
        if m.geom_group[g]==2 and m.geom_type[g]==mujoco.mjtGeom.mjGEOM_MESH:
            mesh=int(m.geom_dataid[g]);a=int(m.mesh_vertadr[mesh]);n=int(m.mesh_vertnum[mesh])
            meshes.append((g,m.mesh_vert[a:a+n].copy()))
    foot_centers=[]
    for g in feet:
        mesh=int(m.geom_dataid[g]);a=int(m.mesh_vertadr[mesh]);n=int(m.mesh_vertnum[mesh])
        foot_centers.append(m.mesh_vert[a:a+n].mean(axis=0))
    rows=[]; heights=[]; force=np.zeros(6); active=False; sample=0
    base_step=mujoco.mj_step
    def observed_step(model,data,*args,**kwargs):
        nonlocal sample
        base_step(model,data,*args,**kwargs)
        if not active: return
        loads=np.zeros(2)
        for k,c in enumerate(d.contact):
            pair={int(c.geom1),int(c.geom2)}
            for j,g in enumerate(feet):
                if pair=={floor,g}:
                    mujoco.mj_contactForce(m,d,k,force)
                    loads[j]+=max(float(force[0]),0.)
        r=d.xmat[sim.trunk_id].reshape(3,3)
        direction=r[:2,0].copy();direction/=np.linalg.norm(direction)
        centers=np.array([d.geom_xpos[g]+d.geom_xmat[g].reshape(3,3)@p for g,p in zip(feet,foot_centers)])
        rows.append((d.time-m.opt.timestep,loads.copy(),d.xpos[sim.trunk_id,:2].copy(),
                     direction,centers[:,:2],d.site_xpos[sites,:2].copy()))
        if sample%20==0:
            heights.append(max(float((verts@d.geom_xmat[g].reshape(3,3)[2,:]+d.geom_xpos[g,2]).max()) for g,verts in meshes))
        sample+=1
    try:
        mujoco.mj_step=observed_step
        for i in range(round(duration/sim.control_dt)):
            active=i>=200
            with contextlib.redirect_stdout(io.StringIO()):sim.step((.4,0,0))
    finally:mujoco.mj_step=base_step
    times=np.array([r[0] for r in rows]);loads=np.array([r[1] for r in rows])
    root=np.array([r[2] for r in rows]);directions=np.array([r[3] for r in rows])
    centers=np.array([r[4] for r in rows]);sitepos=np.array([r[5] for r in rows])
    all_thresholds={}
    for threshold in (.02,.05,.1):
        touching=loads>threshold
        events=[]
        for j in range(2):
            events.extend((int(k),j) for k in np.flatnonzero(touching[1:,j]&~touching[:-1,j])+1)
        events.sort()
        lengths=[]; widths=[]; site_lengths=[]; same_time_lengths=[];root_advances=[];intervals=[];sides=[]
        for (a,j),(b,k) in zip(events,events[1:]):
            if j==k:continue
            direction=directions[a]+directions[b];direction/=np.linalg.norm(direction)
            lateral=np.array([-direction[1],direction[0]])
            delta=centers[b,k]-centers[a,j]
            lengths.append(delta@direction);widths.append(abs(delta@lateral))
            site_lengths.append((sitepos[b,k]-sitepos[a,j])@direction)
            same_time_lengths.append((centers[b,k]-centers[b,j])@directions[b])
            root_advances.append((root[b]-root[a])@direction)
            intervals.append(times[b]-times[a]);sides.append(k)
        step_frequency=(len(events)-1)/(times[events[-1][0]]-times[events[0][0]])
        forward_speed=np.sum(np.einsum('ij,ij->i',np.diff(root,axis=0),(directions[:-1]+directions[1:])/2))/(times[-1]-times[0])
        all_thresholds[str(threshold)]=dict(events=len(events),
            alternation=float(np.mean(np.diff([j for _,j in events])!=0)),
            cadence_steps_s=float(step_frequency),forward_speed_m_s=float(forward_speed),
            speed_divided_by_cadence_m=float(forward_speed/step_frequency),
            alternating_footfall_length_m=stats(lengths),
            foot_site_step_length_m=stats(site_lengths),
            fore_aft_feet_separation_at_touchdown_m=stats(same_time_lengths),
            step_width_m=stats(widths),body_advance_per_step_m=stats(root_advances),
            step_interval_s=stats(intervals),
            left_right_step_length_m=[stats(np.array(lengths)[np.array(sides)==j]) for j in range(2)])
    np.savez_compressed(ROOT/("artifacts/step-measurement-"+mode+".npz"),
                        time=times,loads=loads,root=root,forward=directions,foot_centers=centers,foot_sites=sitepos)
    return dict(mode=mode,simulation_s=duration,excluded_start_s=4.,sample_rate_hz=200,
                floor_to_highest_visual_mesh_vertex_m=stats(heights),
                sample_count=len(rows),contact_thresholds_N=all_thresholds)

report=dict(method="Original simulation unmodified; passive observation after each mj_step. Contact-derived transforms are labelled at time minus dt. Steps use consecutive opposite-foot touchdown landmarks projected on mean torso heading. Height uses exact visible-mesh vertex maxima sampled at 10Hz. Foot landmarks are mesh-vertex centroids, cross-checked against native foot sites. Cadence includes both feet.",
            original=measure("walk"),tempo=measure("tempo"))
(ROOT/"artifacts/penguin-step-measurement.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
print(json.dumps(report,indent=2))
