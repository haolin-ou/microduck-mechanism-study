from pathlib import Path
import json
import numpy as np
root=Path(r'D:\Microduck')
base=json.loads((root/'artifacts/penguin-step-measurement.json').read_text())
def summarize(a):
    a=np.asarray(a);return dict(mean=float(a.mean()),sd=float(a.std()),min=float(a.min()),max=float(a.max()))
report=dict(method="200Hz passive observation. Ground-load threshold 0.05N; ignore touchdowns preceded by under 50ms airborne (5ms force dropouts observed). Also calculate 30ms/80ms thresholds to verify robustness. Opposite-foot spatial step uses mesh-vertex centroids projected on mean torso heading. Model height = floor to highest visible vertex, averaged over steady walking. Steps not strides.")
for key,mode in [('original','walk'),('tempo','tempo')]:
    d=np.load(root/('artifacts/step-measurement-'+mode+'.npz'))
    t=d['time'];c=d['loads']>.05;fp=d['foot_centers'];site=d['foot_sites'];direction=d['forward'];body=d['root']
    checks={}
    for min_air in (.03,.05,.08):
        events=[]
        for j in (0,1):
            edges=np.r_[0,np.flatnonzero(c[1:,j]!=c[:-1,j])+1,len(t)]
            for a,b in zip(edges,edges[1:]):
                if b<len(t) and not c[a,j] and t[b]-t[a]>=min_air:
                    events.append((int(b),j))
        events.sort()
        values=[];site_values=[];widths=[];intervals=[];sides=[];body_values=[]
        for (a,j),(b,k) in zip(events,events[1:]):
            assert j!=k,(mode,a,b)
            f=direction[a]+direction[b];f/=np.linalg.norm(f)
            values.append((fp[b,k]-fp[a,j])@f)
            site_values.append((site[b,k]-site[a,j])@f)
            body_values.append((body[b]-body[a])@f)
            widths.append(abs((fp[b,k]-fp[a,j])@np.array([-f[1],f[0]])))
            intervals.append(t[b]-t[a]);sides.append(k)
        cadence=(len(events)-1)/(t[events[-1][0]]-t[events[0][0]])
        checks[str(min_air)]=dict(steps=len(values),cadence_steps_s=float(cadence),step_length_m=summarize(values),
            step_width_m=summarize(widths),foot_site_step_length_m=summarize(site_values),
            body_advance_per_step_m=summarize(body_values),step_interval_s=summarize(intervals),
            left_right_step_length_m=[summarize(np.array(values)[np.array(sides)==j]) for j in (0,1)])
    report[key]=dict(height_m=base[key]['floor_to_highest_visual_mesh_vertex_m'],
        forward_speed_m_s=base[key]['contact_thresholds_N']['0.05']['forward_speed_m_s'],
        measurements=checks)
penguin_h=.681;penguin_step=.11;penguin_speed=.26
current=report['tempo'];h=current['height_m']['mean'];length=current['measurements']['0.05']['step_length_m']['mean']
target=penguin_step*h/penguin_h
report['reference']=dict(study="Kurz et al. 2008, DOI 10.1016/j.jtbi.2008.01.012",height_m=penguin_h,
    mean_speed_m_s=penguin_speed,step_length_approx_m= penguin_step,
    step_source="Approximate reading of Figure 2, about 11 cm; not raw numerical data.",
    paper_url="https://www.sciencedirect.com/science/article/pii/S0022519308000246",
    figure_url="https://ars.els-cdn.com/content/image/1-s2.0-S0022519308000246-gr2.jpg")
report['comparison']=dict(geometric_height_scaled_target_step_m=target,
    current_step_excess_fraction=length/target-1,
    current_step_reduction_fraction=1-target/length,
    original_length_height_ratio=report['original']['measurements']['0.05']['step_length_m']['mean']/report['original']['height_m']['mean'],
    current_length_height_ratio=length/h,penguin_length_height_ratio=penguin_step/penguin_h,
    current_cadence_times_target_step_m_s=target*current['measurements']['0.05']['cadence_steps_s'],
    same_study_approx_cadence_steps_s=penguin_speed/penguin_step,
    height_scaled_speed_if_cadence_preserved_m_s=penguin_speed*h/penguin_h,
    limitation="Geometric visual reference for this one study's slow level walk; body-height scaling is not dynamic similarity or an optimum robot controller setting. No controller edits made.")
out=root/'artifacts/penguin-step-comparison.json';out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
print(json.dumps(report,indent=2))
