import sys,json
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry,_aabb_distance,_crossing_contacts
P=ROOT/'artifacts/shell-fit';J=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));A=np.load(P/'reference-motion/snapshots.npz');FR=json.load(open(P/'reference-motion/frames.json'));meta=json.load(open(P/'feet_fitted.json',encoding='utf8'));fitted=np.load(P/'feet_fitted_meshes.npz');results=[]
for pi,pose in enumerate(J['poses']):
 shell=[];robots=[];cross=[];mutual=[]
 for m in meta['meshes']:
  parent=m['parent'];v=fitted[m['vertices']];f=fitted[m['faces']];r0=np.array(FR[0][parent]['rotation']);p0=np.array(FR[0][parent]['pos']);rp=np.array(FR[pi][parent]['rotation']);pp=np.array(FR[pi][parent]['pos']);v=(v-p0)@r0@rp.T+pp;shell.append((m,_Geometry(v,f,64)))
 for m in pose['meshes']:
  if m['kind']!='robot':continue
  v=np.array(A[m['vertices']],dtype=float);lo=v.min(0);hi=v.max(0)
  candidates=[(s,g) for s,g in shell if not np.any(g.lower>hi) and not np.any(g.upper<lo)]
  if not candidates:continue
  r=_Geometry(v,np.array(A[m['faces']]),64)
  for s,g in candidates:
   overlaps=g.bvh.overlap(r.bvh)
   if overlaps:cross.append(dict(shell=s['id'],robot=m['id'],robot_name=m['name'],triangle_pairs=len(overlaps),contacts_mm=(np.array(_crossing_contacts(g,r,overlaps))*1000).tolist()))
 for i,(s,g) in enumerate(shell):
  for t,h in shell[i+1:]:
   if s['parent']==t['parent'] or _aabb_distance(g,h)>0:continue
   overlaps=g.bvh.overlap(h.bvh)
   if overlaps:mutual.append(dict(shells=[s['id'],t['id']],triangle_pairs=len(overlaps)))
 row=dict(index=pi,name=pose['name'],robot_crossings=cross,foot_mutual_crossings=mutual,floor_mm={parent:min(g.lower[2]*1000 for m,g in shell if m['parent']==parent) for parent in ['ankle_left','ankle_right']});results.append(row);print(pi,'robot',len(cross),'mutual',len(mutual),'floor',row['floor_mm'],flush=True)
summary=dict(pose_count=len(results),robot_crossing_pairs=sum(len(p['robot_crossings']) for p in results),foot_mutual_crossing_pairs=sum(len(p['foot_mutual_crossings']) for p in results),standing_floor_mm=results[0]['floor_mm'],all_pose_min_floor_mm=min(z for p in results for z in p['floor_mm'].values()))
json.dump(dict(summary=summary,poses=results),open(P/'feet_fitted_validation.json','w',encoding='utf8'),ensure_ascii=False,indent=2);print('SUMMARY',summary,flush=True)
