import bpy,bmesh,sys,json
from pathlib import Path
import numpy as np
from mathutils import Vector
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'model_editor'));from shell_collision import _Geometry
P=ROOT/'artifacts/shell-fit';j=json.load(open(P/'reference-motion/snapshots.json',encoding='utf8'));a=np.load(P/'reference-motion/snapshots.npz');pm=np.load(P/'feet_outer_patch.npz');sm=np.load(P/'feet_safe_volume.npz');raw={m['id']:(np.array(a[m['vertices']],dtype=float)*1000,np.array(a[m['faces']])) for m in j['poses'][0]['meshes']};proof={};report={}
def obj(name,v,f):
 me=bpy.data.meshes.new(name);me.from_pydata(v.tolist(),[],f.tolist());ob=bpy.data.objects.new(name,me);bpy.context.collection.objects.link(ob);bm=bmesh.new();bm.from_mesh(me);bmesh.ops.remove_doubles(bm,verts=list(bm.verts),dist=.00001);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me);bm.free();return ob
def geom(ob):
 ob.data.calc_loop_triangles();return np.array([x.co[:] for x in ob.data.vertices]),np.array([t.vertices[:] for t in ob.data.loop_triangles])
def modify(ob,cutter,operation):
 bpy.context.view_layer.objects.active=ob;mod=ob.modifiers.new(operation,'BOOLEAN');mod.operation=operation;mod.solver='EXACT';mod.object=cutter;mod.use_self=True;mod.use_hole_tolerant=True;bpy.ops.object.modifier_apply(modifier=mod.name)
def inside(g,point,direction):
 p=Vector(point);hits=0
 for _ in range(50):
  hit,n,i,d=g.bvh.ray_cast(p,direction,1000)
  if hit is None:return bool(hits%2)
  p=hit+direction*.001;hits+=1
 return bool(hits%2)
dirs=[Vector(d).normalized() for d in [(1,.371,.529),(.543,1,.231),(.265,.475,1)]]
for parent,ids,sids,t in [('ankle_left',['28','30'],['35','33'],[1.36,-14.8,-4.19999]),('ankle_right',['110','113'],['116','114'],[1.36,14.8,-4.19999])]:
 obs=[obj(i,raw[i][0]*1.4+np.array(t),raw[i][1]) for i in sids];modify(obs[0],obj('patch',pm[parent+'_v'],pm[parent+'_f']),'UNION');modify(obs[1],obj('solepatch',pm[parent+'_sole_v'],pm[parent+'_sole_f']),'UNION');modify(obs[0],obs[1],'UNION');modify(obs[0],obj('safe',sm[parent+'_v'],sm[parent+'_f']),'INTERSECT');v,f=geom(obs[0]);g=_Geometry(v,f,16);proof[parent+'_v']=v;proof[parent+'_f']=f;exposed=[];cross=[];total=0
 for rid in ids:
  rg=_Geometry(*raw[rid],8);ov=g.bvh.overlap(rg.bvh)
  if ov:cross.append(dict(robot=rid,triangle_pairs=len(ov)))
  for point in raw[rid][0]:
   total+=1
   if inside(g,point,dirs[0]):continue
   if sum(inside(g,point,d) for d in dirs)>1:continue
   exposed.append(dict(robot=rid,point_mm=point.tolist(),distance_mm=g.bvh.find_nearest(Vector(point))[3]))
 report[parent]=dict(total_vertices=total,exposed_count=len(exposed),exposed=exposed,crossings=cross);print(parent,'vertices',total,'exposed',len(exposed),'crossings',cross,flush=True)
np.savez_compressed(P/'feet_outer_proof_meshes.npz',**proof);json.dump(report,open(P/'feet_outer_proof.json','w'),indent=2)

