import json,numpy as np,trimesh
from pathlib import Path
from scipy.spatial import ConvexHull,HalfspaceIntersection
P=Path(__file__).parent;D=P/'reference-motion';meta=json.loads((D/'snapshots.json').read_text(encoding='utf-8'));a=np.load(D/meta['arrays_file']);frames=json.loads((D/'frames.json').read_text());f0=frames[0]['trunk_base'];r0=np.array(f0['rotation']);p0=np.array(f0['pos'])
def pull(v,i):
 f=frames[i]['trunk_base'];return(v-np.array(f['pos']))@np.array(f['rotation'])@r0.T+p0
ids={name:set() for name in ('torso','left_leg','right_leg','neck')}
for m in meta['poses'][0]['meshes']:
 if m['kind']!='robot':continue
 if m['region']=='torso':ids['torso'].add(m['id'])
 elif m['region']=='legs':ids['left_leg' if np.mean(a[m['vertices']][:,1])>0 else 'right_leg'].add(m['id'])
 elif m['parent'] not in ('jaw_soft','yaw_roll_motion'):ids['neck'].add(m['id'])
records=[];out={};directions=np.concatenate([trimesh.creation.icosphere(subdivisions=3).vertices,np.eye(3),-np.eye(3)])
for name,selection in ids.items():
 points=[]
 for i,pose in enumerate(meta['poses']):
  for m in pose['meshes']:
   if m['id'] in selection:
    v=pull(a[m['vertices']],i);points.append(v[ConvexHull(v).vertices])
 v=np.concatenate(points);v=v[ConvexHull(v).vertices];support=(directions@v.T).max(1)+.002
 w=HalfspaceIntersection(np.column_stack((directions,-support)),v.mean(0)).intersections;h=ConvexHull(w);f=h.simplices.copy();n=np.cross(w[f[:,1]]-w[f[:,0]],w[f[:,2]]-w[f[:,0]]);flip=(n*h.equations[:,:3]).sum(1)<0;f[flip]=f[flip][:,[0,2,1]]
 out[name+'_v']=w;out[name+'_f']=f;records.append(dict(name=name,vertices=name+'_v',faces=name+'_f',clearance_mm=2))
np.savez_compressed(P/'torso_cutters.npz',**out);(P/'torso_cutters.json').write_text(json.dumps(dict(arrays_file='torso_cutters.npz',cutters=records),indent=2),encoding='utf-8')
cfg=json.loads((P/'torso_transform.json').read_text());cfg['translation_mm'][2]-=2;cfg['body_center_mm'][2]-=2;cfg['body_bounds_z_mm']=[v-2 for v in cfg['body_bounds_z_mm']];(P/'torso_final_transform.json').write_text(json.dumps(cfg,indent=2),encoding='utf-8')
print('Body cavity and neck/leg sweep cutters prepared')
