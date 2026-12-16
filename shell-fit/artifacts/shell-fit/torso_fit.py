from pathlib import Path
import json,numpy as np
from scipy.optimize import minimize
from scipy.spatial import ConvexHull
root=Path(__file__).parent
s=json.loads((root/'reference-motion/snapshots.json').read_text(encoding='utf-8'));frames=json.loads((root/'reference-motion/frames.json').read_text())
a=np.load(root/'reference-motion/snapshots.npz')
base=frames[0]['trunk_base'];r0=np.array(base['rotation']);t0=np.array(base['pos'])
points=[]
for i,pose in enumerate(s['poses']):
 rp=np.array(frames[i]['trunk_base']['rotation']);tp=np.array(frames[i]['trunk_base']['pos'])
 for m in pose['meshes']:
  if m['kind']!='robot' or m['parent'].startswith('ankle_') or m['region']=='head':continue
  v=(a[m['vertices']]-tp)@rp@r0.T+t0
  if m['region']=='legs':v=v[v[:,2]>=.045]
  if len(v):points.append(v)
v=np.concatenate(points);v=v[ConvexHull(v).vertices]
c0=np.array([-.012,0,.121]);r=np.array([.0741,.0882,.07952])
# 2mm inset is conservative in every principal direction.
def cons(x):
 c=np.array([x[0],0,x[1]]);rnew=r*x[2]-.002
 return 1-np.sum(((v-c)/rnew)**2,axis=1)
result=minimize(lambda x:x[2]+.1*(x[1]-.098)**2,np.array([-.01,.098,1.12]),method='SLSQP',bounds=[(-.03,.01),(.085,.115),(1,1.5)],constraints=[{'type':'ineq','fun':cons}],options={'ftol':1e-10,'maxiter':400})
x=result.x
# Rounded up slightly for mesh faceting and construction margin.
scale=max(1.05,np.ceil(x[2]*100)/100);center=np.array([x[0],0,x[1]]);shift=center-scale*c0
out={'scale':float(scale),'translation_mm':(shift*1000).tolist(),'body_center_mm':(center*1000).tolist(),'body_bounds_z_mm':[(center[2]-scale*r[2])*1000,(center[2]+scale*r[2])*1000],'target':'all torso plus non-ankle leg surfaces above reference z45mm across22poses','margin_mm':2,'optimizer_success':bool(result.success),'minimum_constraint':float(np.min(cons([center[0],center[2],scale]))),'target_hull_vertices':len(v)}
(root/'torso_transform.json').write_text(json.dumps(out,indent=2),encoding='utf-8');print(json.dumps(out))
