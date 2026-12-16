import json,numpy as np,trimesh
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
P=Path(__file__).resolve().parent; d=json.loads((P/'reference-motion/snapshots.json').read_text(encoding='utf-8')); a=np.load(P/'reference-motion'/d['arrays_file']); hd=json.loads((P/'head_final_meshes.json').read_text(encoding='utf-8')); ha=np.load(P/hd['arrays_file']); cfg=hd['transform']; s=cfg['scale']; t=np.array(cfg['translation_mm'])/1000
im=Image.new('RGB',(1600,1000),'white'); draw=ImageDraw.Draw(im); font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',24); small=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',19); large=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',32)
draw.text((60,25),'Head fit: actual material sections and unchanged robot',font=large,fill='#263445')
for pane,(normal,axes,title) in enumerate([([0,1,0],[0,2],'Sagittal section (Y = 0)'),([1,0,0],[1,2],'Transverse section (X = 0)')]):
 left=60+pane*790; top=115; factor=2.25
 def screen(p): return (left+(p[axes[0]]*1000+145)*factor,top+(400-p[2]*1000)*factor)
 for x in range(-100,151,50):
  xx=left+(x+145)*factor; draw.line([(xx,top),(xx,top+285*factor)],fill='#e6e9ee'); draw.text((xx-18,top+285*factor+10),str(x),font=small,fill='#657080')
 for z in range(150,401,50):
  yy=top+(400-z)*factor; draw.line([(left,yy),(left+290*factor,yy)],fill='#e6e9ee'); draw.text((left-40,yy-10),str(z),font=small,fill='#657080')
 def section(v,f,color,lw=2):
  tm=trimesh.Trimesh(v,f,process=False); seg=trimesh.intersections.mesh_plane(tm,np.array(normal),np.zeros(3))
  for line in seg:
   if np.min(line[:,2])>=0.115 and np.max(line[:,2])<=0.400 and np.max(np.abs(line[:,axes[0]]))<=0.145: draw.line([screen(line[0]),screen(line[1])],fill=color,width=lw)
 for m in hd['meshes']:
  if m['id'] in ['68','80']: section(ha[m['vertices']],ha[m['faces']],'#dc9823' if m['id']=='68' else '#596878',3)
 for m in d['poses'][0]['meshes']:
  if m['kind']=='robot' and m['region'] in ['head','torso']: section(a[m['vertices']],a[m['faces']],'#207cc1' if m['parent'] in ['jaw_soft','yaw_roll_motion'] else '#a44250',1)
 draw.text((left,78),title,font=font,fill='#263445'); draw.text((left+230,top+285*factor+45),('X' if axes[0]==0 else 'Y')+' (mm)',font=font,fill='#657080')
draw.text((70,860),'Gold: face material   Gray: hat material   Blue: target head   Red: neck / torso',font=font,fill='#334155')
draw.text((70,905),'Real Boolean cavity and neck opening. 22 discrete poses: 0 triangle-surface crossings.',font=font,fill='#334155')
im.save(P/'head_sections.png')
outer=json.loads((P/'head_outer_envelope_validation.json').read_text(encoding='utf-8')); final=json.loads((P/'head_final_validation.json').read_text(encoding='utf-8')); integrity=json.loads((P/'head_mesh_integrity.json').read_text(encoding='utf-8'))
summary=dict(transform=cfg,coordinate_formula='v_fitted_reference_world = scale * v_original_reference_world + translation_mm / 1000',output_coordinates='head_final_meshes.npz already contains fitted and Boolean-cut reference-pose world coordinates in metres. Attach through inverse reference jaw_soft frame, then follow jaw_soft. Do not apply transform again.',source_pose=d['poses'][0]['name'],target_head_parents=['jaw_soft','yaw_roll_motion'],target_component_pose_instances=sum(x['components'] for p in outer['poses'] for x in p['head_containment']),outer_envelope_containment=dict(outside_component_instances=sum(x['outside_face_components'] for p in outer['poses'] for x in p['head_containment']),face_boundary_crossing_triangle_pairs=sum(x['boundary_crossings'] for p in outer['poses'] for x in p['head_containment'])),final_real_material_occupancy_component_instances=sum(x['inside_face_components'] for p in final['poses'] for x in p['head_containment']),robot_shell_crossings_after_boolean=final['summary'],robot_shell_crossings_without_openings=outer['summary'],final_bounds_mm=final['bounds_mm'],final_face_bounds_mm=final['face_bounds_mm'],cutters=['head_cavity','neck_sweep','trunk_sweep'],nominal_cutter_clearance_mm=2,topology=integrity,limitations=['Only the 22 supplied poses are certified; no continuous animation sweep guarantee.','Swept convex support cutters are conservative, so the opening can be larger than the minimum for individual poses.','Torso-shell/head-shell adjacency is left to combined integration validation.','Decorative fur was not supplied in snapshots and is not collision-certified.','Material 92 embroidery is non-watertight in the source and remains so.'],files=dict(mesh_metadata='head_final_meshes.json',mesh_arrays='head_final_meshes.npz',validation='head_final_validation.json',outer_containment='head_outer_envelope_validation.json',cutters='head_cutters.json',sections='head_sections.png'))
(P/'head_fit_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8'); print(json.dumps({k:summary[k] for k in ['outer_envelope_containment','final_real_material_occupancy_component_instances','robot_shell_crossings_after_boolean','robot_shell_crossings_without_openings']},indent=2))


