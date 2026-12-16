import json,hashlib
from pathlib import Path
P=Path(__file__).resolve().parent
read=lambda n:json.load(open(P/n,encoding='utf8'))
fit=read('feet_fitted.json')
s={
 'status':'validated geometry, with disclosed gait/ground limitation',
 'reference':'reference-motion pose 0, original 375.9 mm shell baseline, unchanged robot',
 'formula':'v_new_world_mm = scale * v_reference_world_mm + translation_mm, followed by listed Boolean geometry edits',
 'transforms':fit['transforms'],
 'final_arrays_file':'feet_fitted_meshes.npz','final_arrays_units':'metres, world coordinates in reference pose',
 'final_mesh_manifest':'feet_fitted.json','stl_units':'millimetres, world coordinates in reference pose',
 'mount_motion':'v_pose = (v_ref - p_ref) @ R_ref @ R_pose.T + p_pose for row vectors; mount matrices in reference-motion/frames.json',
 'geometry_edits':[
  'Uniform 1.4 scaling of each complete three-material foot group with independent mirrored translations.',
  'Closed exact Boolean cavity subtracts conservative 22-pose swept convex envelope of ankle, lower leg and upper-leg vertices below 75 mm in ankle reference space; 518 support planes each offset outward 1 mm.',
  'Closed medial Boolean trim keeps each shoe at least 1 mm on its own side of the moving mid-plane between ankle mounts for every sampled pose.',
  'Rounded conservative 2.5 mm envelope of mechanical sole+foot is united into black sole below z=12.5 mm and peach upper above z=11 mm before cavity subtraction, correcting small heel/inner-edge thin walls without altering the main silhouette.',
  'Original source meshes and robot geometry remain untouched; all six final materials are closed manifold solids.'
 ],
 'validation':read('feet_fitted_validation.json')['summary'],
 'outer_enclosure':read('feet_outer_proof.json'),
 'clearance':read('feet_clearance.json'),
 'apertures':read('feet_aperture.json'),
 'limitations':[
  '22 exported poses are samples, not a continuous motion proof.',
  'Mechanical feet already penetrate ground by up to 2.251 mm in source gait. Enlarged true shoe tips reach -10.772 mm in pose 13 while standing soles remain >=0 mm. No source robot motion or shoe floor was hidden or removed to conceal this.',
  'Clearance figures are all-vertex and all-face-centroid nearest-surface samples, upper bounds on the exact minimum; the 1 mm keepout is a conservative geometric construction.',
  'Torso and head shell contact must be checked by the integrator against this final geometry.'
 ],
 'file_sha256':{Path(m['stl']).name:hashlib.sha256(Path(m['stl']).read_bytes()).hexdigest() for m in fit['meshes']}
}
json.dump(s,open(P/'feet_delivery.json','w',encoding='utf8'),ensure_ascii=False,indent=2)
print('Saved feet_delivery.json, final 6 STL meshes, no pending foot geometry edits.')
