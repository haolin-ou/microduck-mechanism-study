import sys,json,time,itertools
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'model_editor'))
from shell_collision import _Geometry,_aabb_distance,_triangle_contact,_crossing_contacts
P=ROOT/'artifacts/shell-fit/reference-motion'
J=json.load(open(P/'snapshots.json',encoding='utf8')); A=np.load(P/'snapshots.npz'); FR=json.load(open(P/'frames.json',encoding='utf8'))
M=J['poses'][0]['meshes']; byid={m['id']:m for m in M}
raw={m['id']:(np.array(A[m['vertices']]),np.array(A[m['faces']])) for m in M}
robot={m['id']:_Geometry(*raw[m['id']],32) for m in M if m['kind']=='robot' and (m['parent'] in ['ankle_left','leg','upper_leg_left','hip_l','trunk_base'])}
S=['33','35','37']
def shapes(s,x,y,z):
    t=np.array([x,y,z])/1000
    return {i:_Geometry(raw[i][0]*s+t,raw[i][1],32) for i in S}
def evaluate(s,x,y,z,contacts=False):
    sg=shapes(s,x,y,z);cross=[]
    for i,g in sg.items():
        for k,r in robot.items():
            if _aabb_distance(g,r)>0:continue
            ov=g.bvh.overlap(r.bvh)
            if ov:
                row={'shell':i,'robot':k,'name':byid[k]['name'],'count':len(ov)}
                if contacts:row['contacts_mm']=(np.array(_crossing_contacts(g,r,ov))*1000).tolist()
                cross.append(row)
    footcross=sum(x['count'] for x in cross if x['robot'] in ['28','30'])
    solecross=sum(x['count'] for x in cross if x['shell']=='33')
    return dict(scale=s,translation_mm=[x,y,z],foot_crossing=footcross,sole_crossing=solecross,triangle_pairs=sum(x['count'] for x in cross),pairs=cross,floor_mm=min(g.lower[2] for g in sg.values())*1000,bounds_mm=[np.min([g.lower for g in sg.values()],0).tolist(),np.max([g.upper for g in sg.values()],0).tolist()])
print('BASE',json.dumps(evaluate(1,0,0,0,True)),flush=True)
best=[];counter=0;start=time.time()
for s in [1.05,1.1,1.15,1.2,1.25,1.3,1.4,1.5]:
 for cx in [-4,0,4,8,12]:
  for cy in [42,46,50,54]:
   for floor in [0,1,2]:
    t=[cx-s*7.6,cy-s*42,floor-s*3]
    q=evaluate(s,*t)
    q['score']=q['foot_crossing']*10+q['sole_crossing']*20+q['triangle_pairs']
    best.append(q); counter+=1
 best.sort(key=lambda q:q['score']);best=best[:25]
 print('DONE',s,'secs',round(time.time()-start),'best',json.dumps(best[:2]),flush=True)
 json.dump(best,open(ROOT/'artifacts/shell-fit/feet_scan.json','w',encoding='utf8'),ensure_ascii=False,indent=2)
print('FINISHED',counter,flush=True)
