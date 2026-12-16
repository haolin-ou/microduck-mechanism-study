import sys,json,numpy as np
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry,_aabb_distance,_crossing_contacts
P=ROOT/'artifacts/shell-fit';J=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));A=np.load(P/'reference-motion/snapshots.npz');FR=json.load(open(P/'reference-motion/frames.json'));SF=json.load(open(P/'leg_sleeves_frames.json'));SM=json.load(open(P/'leg_sleeves.json',encoding='utf8'));SA=np.load(P/'leg_sleeves.npz');others=[]
for filename,arrayfile,label in [('feet_fitted.json','feet_fitted_meshes.npz','feet'),('head_final_meshes.json','head_final_meshes.npz','head'),('torso_before_seams.json','torso_before_seams.npz','torso')]:
 mm=json.load(open(P/filename,encoding='utf8'));aa=np.load(P/arrayfile)
 for m in mm['meshes']:others.append((m,np.array(aa[m['vertices']]),np.array(aa[m['faces']]),label))
results=[]
for pi,pose in enumerate(J['poses']):
 sleeves=[]
 for m in SM['meshes']:
  f=SF[m['parent']][pi];v=SA[m['vertices']]@np.array(f['rotation_row'])+np.array(f['translation_mm'])/1000;sleeves.append((m,_Geometry(v,SA[m['faces']],32)))
 crossings=[]
 for rm in pose['meshes']:
  if rm['kind']!='robot':continue
  v=np.array(A[rm['vertices']],float);lo=v.min(0);hi=v.max(0);selected=[(m,g) for m,g in sleeves if not np.any(g.lower>hi) and not np.any(g.upper<lo)]
  if not selected:continue
  r=_Geometry(v,np.array(A[rm['faces']]),16)
  for m,g in selected:
   ov=g.bvh.overlap(r.bvh)
   if ov:crossings.append(dict(type='robot',sleeve=m['id'],other=rm['id'],name=rm['name'],triangle_pairs=len(ov)))
 for om,v0,f,label in others:
  parent=om['parent'];r0=np.array(FR[0][parent]['rotation']);p0=np.array(FR[0][parent]['pos']);rp=np.array(FR[pi][parent]['rotation']);pp=np.array(FR[pi][parent]['pos']);v=(v0-p0)@r0@rp.T+pp;lo=v.min(0);hi=v.max(0);selected=[(m,g) for m,g in sleeves if not np.any(g.lower>hi) and not np.any(g.upper<lo)]
  if not selected:continue
  r=_Geometry(v,f,16)
  for m,g in selected:
   ov=g.bvh.overlap(r.bvh)
   if ov:crossings.append(dict(type=label,sleeve=m['id'],other=om['id'],name=om['name'],triangle_pairs=len(ov),contacts_mm=(np.array(_crossing_contacts(g,r,ov))*1000).tolist() if pi==0 else []))
 for i,(m,g) in enumerate(sleeves):
  for n,h in sleeves[i+1:]:
   if _aabb_distance(g,h)>0:continue
   ov=g.bvh.overlap(h.bvh)
   if ov:crossings.append(dict(type='sleeve',sleeve=m['id'],other=n['id'],triangle_pairs=len(ov)))
 row=dict(index=pi,name=pose['name'],crossings=crossings);results.append(row);print(pi,{k:sum(x['type']==k for x in crossings) for k in ['robot','head','feet','torso','sleeve']},flush=True)
summary={k:sum(x['type']==k for p in results for x in p['crossings']) for k in ['robot','head','feet','torso','sleeve']};json.dump(dict(pose_count=22,summary_crossing_pairs=summary,poses=results),open(P/'leg_sleeves_validation.json','w',encoding='utf8'),ensure_ascii=False,indent=2);print('SUMMARY',summary,flush=True)
