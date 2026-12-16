import json,numpy as np
from pathlib import Path
P=Path(__file__).resolve().parent; d=json.loads((P/'reference-motion/snapshots.json').read_text(encoding='utf-8')); a=np.load(P/'reference-motion'/d['arrays_file']); frames=json.loads((P/'reference-motion/frames.json').read_text(encoding='utf-8')); p0=np.array(frames[0]['trunk_base']['pos']); R0=np.array(frames[0]['trunk_base']['rotation']); low=.149; high=.185; pts=[]; transforms=[]
for i,pose in enumerate(d['poses']):
 frame=frames[i]['trunk_base']; pi=np.array(frame['pos']); Ri=np.array(frame['rotation']); rowR=R0@Ri.T; rowt=pi-p0@rowR; transforms.append(dict(pose=i,name=pose['name'],row_rotation=rowR.tolist(),translation_m=rowt.tolist(),max_residual_mm=0))
 for m in pose['meshes']:
  if m['kind']!='robot': continue
  v=(a[m['vertices']]-pi)@Ri@R0.T+p0; f=a[m['faces']]; z=v[f,2]; chosen=(z.min(1)<=high)&(z.max(1)>=low)
  if chosen.any(): pts.append(v[np.unique(f[chosen])])
pts=np.concatenate(pts); N=128; ang=np.arange(N)*2*np.pi/N; normals=np.column_stack([np.cos(ang),np.sin(ang)]); support=np.max(normals@pts[:,:2].T,axis=1)
def poly(margin):
 sup=support+margin; return np.array([np.linalg.solve(normals[[i,(i+1)%N]],sup[[i,(i+1)%N]]) for i in range(N)])
inner=poly(.0015); outer=poly(.003); vv=[]
for ring,z in [(outer,low),(outer,high),(inner,low),(inner,high)]: vv.extend(np.column_stack([ring,np.full(N,z)]).tolist())
ff=[]
for i in range(N):
 j=(i+1)%N
 for quad in [(i,j,N+j,N+i),(2*N+i,3*N+i,3*N+j,2*N+j),(i,2*N+i,2*N+j,j),(N+i,N+j,3*N+j,3*N+i)]: ff.extend([[quad[0],quad[1],quad[2]],[quad[0],quad[2],quad[3]]])
v=np.array(vv); f=np.array(ff,dtype=np.int32); np.savez_compressed(P/'neck_sleeve_compact.npz',neck_sleeve_v=v,neck_sleeve_f=f)
part=dict(id='neck_sleeve',name='颈部护领 · 中空奶油色',parent='trunk_base',parent_mount='trunk_base',region='head',shell_region='head',kind='shell',layer='surface',color='#D3AF65',vertices='neck_sleeve_v',faces='neck_sleeve_f',world_bounds_mm=(np.array([v.min(0),v.max(0)])*1000).tolist(),nominal_clearance_mm=1.5,wall_mm=1.5,open_ends=True)
meta=dict(arrays_file='neck_sleeve_compact.npz',units='metres',reference_pose=0,parts=[part],meshes=[part],method='True hollow vertical support-profile collar: 22-pose robot triangle sweep within Z149..185mm, then 1.5mm inner clearance and 1.5mm wall. Full circumferential walls retained, no collision-face deletion.'); (P/'neck_sleeve_compact.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8'); (P/'neck_sleeve_compact_meshes.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8'); (P/'neck_sleeve_mount_transforms.json').write_text(json.dumps(transforms,ensure_ascii=False,indent=2),encoding='utf-8'); print(part)

