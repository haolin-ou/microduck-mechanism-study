import json,numpy as np
from pathlib import Path
from scipy.spatial import ConvexHull, HalfspaceIntersection
import trimesh
BASE=Path(__file__).resolve().parent; P=BASE/'reference-motion'; d=json.loads((P/'snapshots.json').read_text(encoding='utf-8')); a=np.load(P/d['arrays_file']); fs=json.loads((P/'frames.json').read_text(encoding='utf-8')); R0=np.array(fs[0]['jaw_soft']['rotation']); p0=np.array(fs[0]['jaw_soft']['pos'])
def pull(v,i):
 f=fs[i]['jaw_soft']; return (v-np.array(f['pos']))@np.array(f['rotation'])@R0.T+p0
out={}; meta=[]
for name,parents in [('head_cavity',{'jaw_soft','yaw_roll_motion'}),('neck_sweep',{'neck','neck_pitch'}),('trunk_sweep',{'trunk_base'})]:
 pts=[]
 for i,p in enumerate(d['poses']):
  for m in p['meshes']:
   if m['kind']=='robot' and m['parent'] in parents:
    v=pull(a[m['vertices']],i); v=v[ConvexHull(v).vertices]; pts.append(v)
 v=np.concatenate(pts); hull=ConvexHull(v); orig=v[hull.vertices]; directions=np.concatenate([trimesh.creation.icosphere(subdivisions=3).vertices,np.eye(3),-np.eye(3)]); support=np.max(directions@orig.T,axis=1)+.002; eq=np.column_stack((directions,-support)); hs=HalfspaceIntersection(eq,orig.mean(0)); v=hs.intersections; hull=ConvexHull(v); f=hull.simplices.copy()
 # scipy hull simplices have arbitrary winding; fix relative hull outward normal
 normals=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]); wrong=(normals*hull.equations[:,:3]).sum(1)<0; f[wrong]=f[wrong][:,[0,2,1]]
 out[name+'_v']=v; out[name+'_f']=f; meta.append(dict(name=name,vertices=name+'_v',faces=name+'_f',bounds_mm=(np.array([v.min(0),v.max(0)])*1000).tolist(),clearance_mm=2.0,method='conservative 648-direction swept support polytope, each support plane offset outward 2mm'))
 print(name,'vertices',len(v),'faces',len(f),'bounds_mm',meta[-1]['bounds_mm'],flush=True)
np.savez_compressed(BASE/'head_cutters.npz',**out); (BASE/'head_cutters.json').write_text(json.dumps(dict(arrays_file='head_cutters.npz',cutters=meta),ensure_ascii=False,indent=2),encoding='utf-8')
config=dict(scale=1.12,translation_mm=[-36.69440718796909,0,-32.46634569944131]); (BASE/'head_final_transform.json').write_text(json.dumps(config,indent=2),encoding='utf-8')

