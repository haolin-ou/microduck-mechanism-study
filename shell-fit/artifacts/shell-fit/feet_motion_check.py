import sys,json,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'model_editor'))
from shell_collision import _Geometry,_aabb_distance,_crossing_contacts
P=ROOT/'artifacts/shell-fit/reference-motion';J=json.load(open(P/'snapshots.json',encoding='utf8'));A=np.load(P/'snapshots.npz');FR=json.load(open(P/'frames.json',encoding='utf8'))
M=J['poses'][0]['meshes'];shells=[m for m in M if m['kind']=='shell' and m['parent'].startswith('ankle_')]
raw={m['id']:(np.array(A[m['vertices']],dtype=float),np.array(A[m['faces']])) for m in shells}
robots=[]
for pose in J['poses']:
 rows=[]
 for m in pose['meshes']:
  if m['kind']!='robot':continue
  v=np.array(A[m['vertices']],dtype=float);f=np.array(A[m['faces']]);rows.append((m,v,f,v.min(0),v.max(0)))
 robots.append(rows)
cache={}
candidates=[('baseline',1,[0,0,0]),('fit_115',1.15,[3.26,5.7,-2.95]),('fit_120',1.2,[2.88,3.6,-2.6]),('fit_130',1.3,[2.12,-0.6,-2.9])]
results=[]
for label,s,tl in candidates:
 result=dict(label=label,transforms={'ankle_left':dict(scale=s,translation_mm=tl),'ankle_right':dict(scale=s,translation_mm=[tl[0],-tl[1],tl[2]])},poses=[],reference_bounds_mm={},touched_faces={})
 for pi,pose in enumerate(J['poses']):
  sg={};footfloor={};row=dict(index=pi,name=pose['name'],robot_crossings=[],left_right_crossings=[])
  for m in shells:
   parent=m['parent'];t=np.array(result['transforms'][parent]['translation_mm'])/1000
   v0,f=raw[m['id']];v=v0*s+t
   if pi==0:result['reference_bounds_mm'][m['id']]=[list(v.min(0)*1000),list(v.max(0)*1000)]
   rf=np.array(FR[0][parent]['rotation']);p0=np.array(FR[0][parent]['pos']);rp=np.array(FR[pi][parent]['rotation']);pp=np.array(FR[pi][parent]['pos']);v=(v-p0)@rf@rp.T+pp
   g=_Geometry(v,f,32);sg[m['id']]=(m,g);footfloor[parent]=min(footfloor.get(parent,999),float(g.lower[2]*1000))
  row['floor_mm']=footfloor
  for mid,(m,g) in sg.items():
   for rm,v,f,lo,hi in robots[pi]:
    if np.any(g.lower>hi) or np.any(g.upper<lo):continue
    key=(pi,rm['id'])
    if key not in cache:cache[key]=_Geometry(v,f,32)
    r=cache[key];ov=g.bvh.overlap(r.bvh)
    if not ov:continue
    faceids=np.unique([x[0] for x in ov]);verts=g.vertices[g.faces[faceids]].reshape(-1,3)
    cr=dict(shell=mid,shell_name=m['name'],robot=rm['id'],robot_name=rm['name'],triangle_pair_count=len(ov),contact_triangle_bounds_mm=[(verts.min(0)*1000).tolist(),(verts.max(0)*1000).tolist()])
    if pi in [0,12,15,20]:cr['sample_contacts_mm']=(np.array(_crossing_contacts(g,r,ov))*1000).tolist()
    row['robot_crossings'].append(cr)
    if rm['id'] not in result['touched_faces'].setdefault(mid,{}):result['touched_faces'][mid][rm['id']]=set()
    result['touched_faces'][mid][rm['id']].update(int(x) for x in faceids)
  for lid,(lm,lg) in sg.items():
   if lm['parent']!='ankle_left':continue
   for rid,(rm,rg) in sg.items():
    if rm['parent']!='ankle_right' or _aabb_distance(lg,rg)>0:continue
    ov=lg.bvh.overlap(rg.bvh)
    if ov:row['left_right_crossings'].append(dict(left=lid,right=rid,triangle_pair_count=len(ov)))
  result['poses'].append(row)
  print(label,pi,'robot pairs',len(row['robot_crossings']),'shell pairs',len(row['left_right_crossings']),'floor',footfloor,flush=True)
 for mid,rmap in result['touched_faces'].items():
  for rid,ids in list(rmap.items()):
   v,f=raw[mid];pts=(v*s+np.array(result['transforms'][next(m['parent'] for m in shells if m['id']==mid)]['translation_mm'])/1000)[f[list(ids)]].reshape(-1,3)
   rmap[rid]=dict(face_count=len(ids),reference_bounds_mm=[(pts.min(0)*1000).tolist(),(pts.max(0)*1000).tolist()],face_indices=sorted(ids))
 result['summary']=dict(pose_count=len(result['poses']),robot_crossing_pairs=sum(len(p['robot_crossings']) for p in result['poses']),robot_triangle_pairs=sum(c['triangle_pair_count'] for p in result['poses'] for c in p['robot_crossings']),left_right_crossing_pairs=sum(len(p['left_right_crossings']) for p in result['poses']),min_ground_mm=min(v for p in result['poses'] for v in p['floor_mm'].values()))
 results.append(result)
 json.dump(results,open(ROOT/'artifacts/shell-fit/feet_motion_results.json','w',encoding='utf8'),ensure_ascii=False,indent=2)
 print('SUMMARY',label,result['summary'],flush=True)
