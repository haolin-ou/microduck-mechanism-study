import json,numpy as np,trimesh
from pathlib import Path
from scipy.spatial import ConvexHull,HalfspaceIntersection
P=Path(__file__).parent;frames=json.loads((P/'reference-motion/frames.json').read_text());meta=json.loads((P/'torso_cutters.json').read_text());old=np.load(P/meta['arrays_file']);out={key:old[key] for key in old.files};records=meta['cutters']
directions=np.concatenate([trimesh.creation.icosphere(subdivisions=3).vertices,np.eye(3),-np.eye(3)])
for parent,label,file,npz in [('jaw_soft','head_shell_clearance','head_final_meshes.json','head_final_meshes.npz'),('ankle_left','left_shoe_clearance','feet_fitted.json','feet_fitted_meshes.npz'),('ankle_right','right_shoe_clearance','feet_fitted.json','feet_fitted_meshes.npz')]:
 data=json.loads((P/file).read_text(encoding='utf-8'));a=np.load(P/npz);v=np.concatenate([a[m['vertices']] for m in data['meshes'] if m['parent']==parent]);v=v[ConvexHull(v).vertices];f0=frames[0][parent];local=(v-np.array(f0['pos']))@np.array(f0['rotation']);points=[]
 for fs in frames:
  moved=local@np.array(fs[parent]['rotation']).T+np.array(fs[parent]['pos']);body=fs['trunk_base'];reference=(moved-np.array(body['pos']))@np.array(body['rotation'])@np.array(frames[0]['trunk_base']['rotation']).T+np.array(frames[0]['trunk_base']['pos']);points.append(reference)
 v=np.concatenate(points);v=v[ConvexHull(v).vertices];support=(directions@v.T).max(1)+.002;w=HalfspaceIntersection(np.column_stack((directions,-support)),v.mean(0)).intersections;h=ConvexHull(w);f=h.simplices.copy();n=np.cross(w[f[:,1]]-w[f[:,0]],w[f[:,2]]-w[f[:,0]]);flip=(n*h.equations[:,:3]).sum(1)<0;f[flip]=f[flip][:,[0,2,1]]
 out[label+'_v']=w;out[label+'_f']=f;records.append(dict(name=label,vertices=label+'_v',faces=label+'_f',clearance_mm=2,method='outer shell convex sweep across22poses, conservative 2mm offset'))
 print(label,'bounds mm',np.round([w.min(0)*1000,w.max(0)*1000],2).tolist())
np.savez_compressed(P/'torso_joint_cutters.npz',**out);(P/'torso_joint_cutters.json').write_text(json.dumps(dict(arrays_file='torso_joint_cutters.npz',cutters=records),indent=2),encoding='utf-8')
