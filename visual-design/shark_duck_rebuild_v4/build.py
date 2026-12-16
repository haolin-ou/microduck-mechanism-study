import bpy, bmesh, math, sys, json, numpy as np
from pathlib import Path
from mathutils import Vector
ROOT=Path(__file__).resolve().parent; OUT=ROOT/'output';OUT.mkdir(exist_ok=True)
MODE=sys.argv[sys.argv.index('--')+1] if '--' in sys.argv else 'shape'
FUR=MODE!='shape'
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
sc=bpy.context.scene;sc.name='01 原图轮廓重建 · 站立'
cols={}
for key,name in [('body','身体与长绒'),('face','脸颊与五官'),('hat','鲨鱼软布帽'),('wing','软翅膀'),('feet','绒布脚套'),('studio','摄影棚')]:
 c=bpy.data.collections.new(name);sc.collection.children.link(c);cols[key]=c

def P(u,v,d=0):return Vector(((u-124)*.001,d,(286-v)*.001))
def uv(p):return p[0]*1000+124,286-p[2]*1000

def mat(name,c,rough=.8,cloth=False):
 m=bpy.data.materials.new(name);m.use_nodes=True;m.diffuse_color=(*c,1);n=m.node_tree.nodes;bs=n.get('Principled BSDF');bs.inputs['Base Color'].default_value=(*c,1);bs.inputs['Roughness'].default_value=rough
 if cloth:
  bs.inputs['Sheen Weight'].default_value=.32;bs.inputs['Sheen Roughness'].default_value=.8
  tex=n.new('ShaderNodeTexNoise');tex.inputs['Scale'].default_value=2800;tex.inputs['Detail'].default_value=2
  bump=n.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.16;bump.inputs['Distance'].default_value=.00012
  m.node_tree.links.new(tex.outputs['Fac'],bump.inputs['Height']);m.node_tree.links.new(bump.outputs[0],bs.inputs['Normal'])
 return m
YELLOW=mat('奶黄绒布',(.77,.55,.19),.85,True);CREAM=mat('浅奶黄脸绒',(.92,.78,.45),.85,True)
GRAY=mat('中灰短绒布',(.08,.078,.08),.92,True);DARKGRAY=mat('深灰刺绣',(.015,.013,.014),.95,True)
WHITE=mat('柔白毛毡',(.94,.93,.86),.93,True);PINK=mat('蜜桃脚绒',(.72,.37,.24),.88,True)
BEAK=mat('蜜桃小喙',(.9,.43,.23),.65,True);SOLE=mat('薄深灰脚底',(.035,.030,.028),.95)
BLACK=mat('黑玻璃纽扣眼',(.0015,.002,.0024),.16);BLACK.node_tree.nodes['Principled BSDF'].inputs['Coat Weight'].default_value=.18
BROWN=mat('眼睛细绒边',(.17,.10,.045),.7);EYEEDGE=mat('鲨鱼眼细灰边',(.34,.33,.31),.65)
FLOOR=mat('暖白摄影台',(.92,.92,.91),.8)

def objmesh(name,verts,faces,material,key):
 me=bpy.data.meshes.new(name);me.from_pydata(verts,[],faces);me.update()
 bm=bmesh.new();bm.from_mesh(me);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(me);bm.free()
 o=bpy.data.objects.new(name,me);cols[key].objects.link(o);me.materials.append(material)
 for p in me.polygons:p.use_smooth=True
 return o

def ell(name,loc,r,material,key):
 bpy.ops.mesh.primitive_uv_sphere_add(segments=48,ring_count=32,location=loc);o=bpy.context.object;o.name=name;o.scale=r;bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
 for c in list(o.users_collection):c.objects.unlink(o)
 cols[key].objects.link(o);o.data.materials.append(material)
 for p in o.data.polygons:p.use_smooth=True
 return o

def curve(name,points,r,material,key,cyclic=False):
 d=bpy.data.curves.new(name,'CURVE');d.dimensions='3D';d.bevel_depth=r;d.bevel_resolution=3;d.resolution_u=8;d.use_fill_caps=True
 s=d.splines.new('BEZIER');s.bezier_points.add(len(points)-1)
 for b,p in zip(s.bezier_points,points):b.co=p;b.handle_left_type='AUTO';b.handle_right_type='AUTO'
 s.use_cyclic_u=cyclic;o=bpy.data.objects.new(name,d);cols[key].objects.link(o);d.materials.append(material);return o

def catmull(points,num=180):
 pts=np.array(points,float);out=[];N=len(pts)
 for a in np.linspace(0,N,num,endpoint=False):
  i=int(a);t=a-i;p0,p1,p2,p3=[pts[j%N] for j in (i-1,i,i+1,i+2)]
  out.append(.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t*t*t))
 return np.array(out)

def radial_outline(points,center,num=192):
 arr=catmull(points,700);rays=arr-np.array(center);ang=np.mod(np.arctan2(rays[:,1],rays[:,0]),math.tau);inds=np.argsort(ang)
 a=ang[inds];r=np.linalg.norm(rays[inds],axis=1);t=np.arange(num)*math.tau/num
 rr=np.interp(t,np.r_[a[-1]-math.tau,a,a[0]+math.tau],np.r_[r[-1],r,r[0]])
 return np.array(center)+np.stack([np.cos(t),np.sin(t)],axis=1)*rr[:,None]

def pillow(name,outline,center,edge_depth,bulge,back,material,key,rows=28,extra=None):
 border=radial_outline(outline,center);N=len(border);vs=[];fs=[]
 for side in (0,1):
  for j in range(rows):
   r=.001+(1-.001)*j/(rows-1)
   for i in range(N):
    u,v=np.array(center)+(border[i]-center)*r
    dome=max(0,1-r*r)**.65
    d=edge_depth+(-bulge if side==0 else back)*dome
    if extra and side==0:d-=extra(u,v)*dome
    vs.append(P(u,v,d))
  base=side*rows*N
  for j in range(rows-1):
   for i in range(N):
    a=base+j*N+i;b=base+j*N+(i+1)%N;fs.append((a,b,b+N,a+N))
  fs.append(tuple(base+i for i in range(N)))
 for i in range(N):
  a=(rows-1)*N+i;b=(rows-1)*N+(i+1)%N;fs.append((a,b,b+rows*N,a+rows*N))
 return objmesh(name,vs,fs,material,key),border

def hairmat(name,lo,hi):
 m=bpy.data.materials.new(name);m.use_nodes=True;nt=m.node_tree;nt.nodes.clear();h=nt.nodes.new('ShaderNodeBsdfHairPrincipled');h.parametrization='COLOR';h.inputs['Roughness'].default_value=.66;h.inputs['Radial Roughness'].default_value=.7
 h.inputs['IOR'].default_value=1.42
 i=nt.nodes.new('ShaderNodeHairInfo');r=nt.nodes.new('ShaderNodeValToRGB');r.color_ramp.elements[0].color=(*lo,1);r.color_ramp.elements[1].color=(*hi,1)
 nt.links.new(i.outputs['Random'],r.inputs['Fac']);nt.links.new(r.outputs['Color'],h.inputs['Color']);out=nt.nodes.new('ShaderNodeOutputMaterial');nt.links.new(h.outputs[0],out.inputs['Surface']);return m
YF=hairmat('奶黄金黄长绒',(.72,.48,.08),(.98,.76,.27));CF=hairmat('脸颊细软绒',(.86,.70,.36),(.98,.88,.62));GF=hairmat('灰色短密绒',(.045,.044,.046),(.12,.117,.12));PF=hairmat('蜜桃短绒',(.60,.27,.15),(.85,.48,.31));WF=hairmat('白毛毡细纤维',(.78,.76,.68),(.98,.96,.88))

def groom(o,count,length,material,seed=1,down=.8,width=.000025,lift=.7,filter=None):
 if not FUR:return
 bpy.context.view_layer.update();m=o.data;m.calc_loop_triangles();rng=np.random.default_rng(seed)
 vs=np.array([v.co[:] for v in m.vertices]);vn=np.array([v.normal[:] for v in m.vertices]);tr=np.array([t.vertices for t in m.loop_triangles]);a=np.linalg.norm(np.cross(vs[tr[:,1]]-vs[tr[:,0]],vs[tr[:,2]]-vs[tr[:,0]]),axis=1)
 cluster=10 if length>.004 else 1;ng=(count+cluster-1)//cluster;gid=np.arange(count)//cluster
 ids=rng.choice(len(tr),ng,p=a/a.sum());ix=tr[ids[gid]];uvv=rng.random((ng,2));s=np.sqrt(uvv[:,0]);gw=np.stack([1-s,s*(1-uvv[:,1]),s*uvv[:,1]],axis=1)
 uvv=rng.random((count,2));s=np.sqrt(uvv[:,0]);cw=np.stack([1-s,s*(1-uvv[:,1]),s*uvv[:,1]],axis=1);w=.3*gw[gid]+.7*cw
 guides=(vs[ix]*gw[gid,:,None]).sum(axis=1)
 roots=(vs[ix]*w[:,:,None]).sum(axis=1);ns=(vn[ix]*w[:,:,None]).sum(axis=1);wm=np.array(o.matrix_world);roots=roots@wm[:3,:3].T+wm[:3,3];guides=guides@wm[:3,:3].T+wm[:3,3];ns=ns@np.linalg.inv(wm[:3,:3]);ns/=np.maximum(np.linalg.norm(ns,axis=1,keepdims=True),1e-9)
 if filter is not None:
  mask=filter(roots);roots=roots[mask];ns=ns[mask];guides=guides[mask];count=len(roots)
 g=np.tile([0.,0.,-1.],(count,1));tan=g-ns*(ns*g).sum(axis=1,keepdims=True);tan/=np.maximum(np.linalg.norm(tan,axis=1,keepdims=True),1e-8);side=np.cross(ns,tan)
 # A fine undercoat interleaved with slightly longer, softly bending fibres.
 field=.5+.5*np.sin(roots[:,0]*330+np.sin(roots[:,2]*170)*2)*np.cos(roots[:,2]*390)
 lengths=length*np.clip(rng.normal(.96,.22,count),.38,1.45)*( .86+.28*field)
 if length>.004:lengths*=np.where(rng.random(count)<.58,.62,1.0)
 sway=.13*np.sin(roots[:,0]*420+roots[:,2]*80)+rng.normal(0,.07,count)
 phase=roots[:,0]*140+roots[:,2]*240
 points=[];K=7
 for t in np.linspace(0,1,K):
  out=lift*math.sin(t*math.pi*.48);sweep=down*(.2*t+.8*t*t)
  wiggle=.07*(np.sin(phase+t*3.4)-np.sin(phase))*t+sway*t*t
  p=roots+ns*(lengths*out)[:,None]+tan*(lengths*sweep)[:,None]+side*(lengths*wiggle)[:,None];p-=(roots-guides)*(.58*t*t if cluster>1 else 0);p[:,2]=np.maximum(p[:,2],.001);points.append(p)
 d=bpy.data.hair_curves.new(o.name+' / 可编辑绒毛');d.add_curves([K]*count);d.attributes['position'].data.foreach_set('vector',np.stack(points,axis=1).astype('f').ravel());r=d.attributes.new('radius','FLOAT','POINT');rad=width*rng.uniform(.7,1.2,count)[:,None]*np.array([.85,1,.95,.8,.58,.31,.025])[None,:];r.data.foreach_set('value',rad.astype('f').ravel());d.materials.append(material)
 ob=bpy.data.objects.new(o.name+' / 绒毛',d);o.users_collection[0].objects.link(ob);ob['strands']=count;return ob

# Body cross-sections follow the reference silhouette; no sphere primitive.
profiles=np.array([(146,123,9,18),(152,123,43,41),(164,122,65,54),(183,121,83,65),(207,122,84,67),(231,124,75,59),(249,123,58,44),(258,121,29,23),(261,121,.5,.5)],float)
def profile_at(v,k):
 x=profiles[:,0];y=profiles[:,k];grad=np.gradient(y,x);j=min(len(x)-2,max(0,int(np.searchsorted(x,v)-1)));h=x[j+1]-x[j];t=(v-x[j])/h
 return (2*t**3-3*t*t+1)*y[j]+(t**3-2*t*t+t)*h*grad[j]+(-2*t**3+3*t*t)*y[j+1]+(t**3-t*t)*h*grad[j+1]
vs=[];fs=[];N=160;rows=72
for j in range(rows):
 v=146+(261-146)*j/(rows-1);cx,rx,dep=[profile_at(v,k) for k in (1,2,3)]
 for i in range(N):
  a=i*math.tau/N;u=cx+rx*math.cos(a);d=dep*.001*math.sin(a)
  d-=.0003*math.sin(a)*math.sin(v*.13+math.cos(a)*3)
  vs.append(P(u,v,d))
for j in range(rows-1):
 for i in range(N):
  a=j*N+i;b=j*N+(i+1)%N;fs.append((a,b,b+N,a+N))
fs.extend([tuple(range(N-1,-1,-1)),tuple((rows-1)*N+i for i in range(N))])
body=objmesh('矮胖身体 · 参考轮廓截面',vs,fs,YELLOW,'body');mod=body.modifiers.new('柔软填充曲面','SUBSURF');mod.levels=2
# Smooth the geometry before grooming to avoid any visible ring transitions.
bpy.context.view_layer.objects.active=body;bpy.ops.object.modifier_apply(modifier=mod.name)
groom(body,430000,.0085,YF,19,.79,.000029,.74)

face_outline=[(62,115),(65,98),(74,83),(88,73),(104,69),(119,69),(134,75),(147,84),(159,99),(169,119),(169,135),(158,146),(139,152),(114,154),(91,151),(75,145),(65,134)]
FC=(116,113);FB=radial_outline(face_outline,FC)
def cheek(u,v):return .005*(math.exp(-((u-86)/19)**2-((v-128)/18)**2)+math.exp(-((u-144)/21)**2-((v-130)/18)**2))
def face_y(u,v):
 a=math.atan2(v-FC[1],u-FC[0])%math.tau;t=a/math.tau*len(FB);i=int(t)%len(FB);edge=FB[i]*(1-t%1)+FB[(i+1)%len(FB)]*(t%1);r=np.linalg.norm(np.array((u,v))-FC)/np.linalg.norm(edge-FC);dome=max(0,1-r*r)**.65
 return -.048-.019*dome-cheek(u,v)*dome
face,_=pillow('脸颊 · 双颊软填充',face_outline,FC,-.048,.019,.034,CREAM,'face',extra=cheek)
def face_hair_mask(p):
 u=p[:,0]*1000+124;v=286-p[:,2]*1000;keep=np.ones(len(p),bool)
 for cx,cy,rx,rz in [(83,105,5.2,7.5),(144,108,7.6,7.9)]:keep&=~(((u-cx)/rx)**2+((v-cy)/rz)**2<1)
 return keep|(p[:,1]>-.040)
groom(face,115000,.0023,CF,28,.42,.000022,.7,face_hair_mask)
for name,u,v,rx,rz in [('左',83,105,5.6,7.9),('右',144,108,8.0,8.3)]:
 d=face_y(u,v);hx=(face_y(u+1,v)-face_y(u-1,v))/.002;hz=(face_y(u,v-1)-face_y(u,v+1))/.002;n=Vector((hx,-1,hz)).normalized()
 for suffix,off,depth,pad,material in [('细棕绒边',.0003,.0011,.00045,BROWN),('黑玻璃',.0011,.0019,0,BLACK)]:
  ob=ell(name+'眼'+suffix,P(u,v,d)+n*off,(rx*.001+pad,depth,rz*.001+pad),material,'face');ob.rotation_euler=n.to_track_quat('Y','Z').to_euler()
# A compact, rounded peach upper bill with the small yellow lower point tucked underneath.
beak=ell('短圆蜜桃上喙',P(105,112,-.076),(.0093,.0105,.0115),BEAK,'face')
for vert in beak.data.vertices:
 zn=vert.co.z/.0115;vert.co.x*=.91+.14*zn
beak.rotation_euler[1]=.22
nt=BEAK.node_tree;geo=nt.nodes.new('ShaderNodeNewGeometry');sep=nt.nodes.new('ShaderNodeSeparateXYZ');r=nt.nodes.new('ShaderNodeMapRange');r.inputs['From Min'].default_value=.161;r.inputs['From Max'].default_value=.182;cr=nt.nodes.new('ShaderNodeValToRGB');cr.color_ramp.elements[0].color=(.88,.57,.22,1);cr.color_ramp.elements[1].color=(.92,.40,.24,1);nt.links.new(geo.outputs['Position'],sep.inputs[0]);nt.links.new(sep.outputs['Z'],r.inputs[0]);nt.links.new(r.outputs[0],cr.inputs[0]);nt.links.new(cr.outputs[0],nt.nodes['Principled BSDF'].inputs['Base Color'])
LOWER=mat('小嘴奶黄下喙',(.9,.66,.23),.72,True)
pillow('小巧奶黄下喙',[(101,119),(108,118),(111,123),(108,129),(104,133),(101,127)],(105,124),-.070,.007,.002,LOWER,'face',18)
# Fitted cloth cap: the visible band joins the mouth aperture to the traced outer silhouette.
HC=(124,106);HO=[(60,117),(61,88),(72,62),(92,43),(121,35),(146,36),(167,47),(182,68),(192,97),(195,123),(191,146),(180,156),(151,161),(119,162),(87,159),(67,150)]
outer=radial_outline(HO,HC);inner=radial_outline(face_outline,HC);N=len(outer)
def hat_y(u,v):
 a=math.atan2(v-HC[1],u-HC[0])%math.tau;t=a/math.tau*N;i=int(t)%N;f=t%1
 ri=np.linalg.norm(inner[i]*(1-f)+inner[(i+1)%N]*f-HC);ro=np.linalg.norm(outer[i]*(1-f)+outer[(i+1)%N]*f-HC);rr=math.hypot(u-HC[0],v-HC[1]);s=max(0,min(1,(rr-ri)/(ro-ri)))
 return -.048*(1-s)+.004*s-.014*math.sin(math.pi*s)
vs=[];fs=[];rows=30
for k in range(rows):
 s=k/(rows-1)
 for i in range(N):
  u,v=inner[i]*(1-s)+outer[i]*s;d=-.048*(1-s)+.004*s-.014*math.sin(math.pi*s)
  d+=.0006*math.sin(u*.31+v*.17)*math.sin(math.pi*s)**2;vs.append(P(u,v,d))
for k in range(rows-1):
 for i in range(N):
  a=k*N+i;b=k*N+(i+1)%N;fs.append((a,b,b+N,a+N))
for k in range(1,31):
 s=k/30
 for i in range(N):
  u,v=np.array(HC)+(outer[i]-HC)*math.cos(s*math.pi/2);vs.append(P(u,v,.004+.073*math.sin(s*math.pi/2)))
for k in range(rows-1,rows+29):
 for i in range(N):
  a=k*N+i;b=k*N+(i+1)%N;fs.append((a,b,b+N,a+N))
def hat_hair_mask(p):
 u=p[:,0]*1000+124;v=286-p[:,2]*1000;keep=np.ones(len(p),dtype=bool)
 for cx,cy,rx,rz,rot in [(70,76,3.7,8.4,-.35),(175,80,6.2,8.8,-.30)]:
  x=(u-cx)*math.cos(rot)+(v-cy)*math.sin(rot);z=-(u-cx)*math.sin(rot)+(v-cy)*math.cos(rot)
  keep&=~((x/rx)**2+(z/rz)**2<1)
 for j in range(3):
  target=105+j*9+2.5*np.sin(np.clip((u-181)/8,0,1)*math.pi)
  keep&=~((u>179.5)&(u<190.5)&(abs(v-target)<1.8))
 return keep|(p[:,1]>.015)
hat=objmesh('鲨鱼帽 · 独立软布壳',vs,fs,GRAY,'hat');groom(hat,240000,.0019,GF,77,.55,.000025,.66,hat_hair_mask)
lip=[P(u,v,-.048-.0005) for u,v in inner]
curve('薄灰缝边',lip,.0017,GRAY,'hat',True)
# Soft tiny felt teeth; each corner is rounded rather than an extruded spike.
angles=np.r_[np.linspace(3.43,5.76,10),np.linspace(.35,2.95,11),.09,3.18]
for k,a in enumerate(angles):
 idx=a/math.tau*N;i=int(idx)%N;f=idx%1;u,v=inner[i]*(1-f)+inner[(i+1)%N]*f
 tangent=(inner[(i+2)%N]-inner[(i-2)%N]);tangent=tangent/np.linalg.norm(tangent);inward=(np.array(HC)-[u,v]);inward/=np.linalg.norm(inward)
 upper=v<110;length=(6.2 if upper else 5.)*(1+.10*math.sin(k*2.4));width=(4.3 if upper else 3.8)*(1+.07*math.cos(k*2.1))
 shape=[np.array((u,v))+tangent*width,np.array((u,v))-tangent*width,np.array((u,v))+inward*length]
 toothverts=[]
 for depth in (-.0004,.0004):
  for x,z in shape:toothverts.append(P(x,z,min(-.049,face_y(x,z)-.0018)+depth))
 tooth=objmesh('柔白毡牙 %02d'%k,toothverts,[(0,1,2),(5,4,3),(0,3,4,1),(1,4,5,2),(2,5,3,0)],WHITE,'hat')
 bevel=tooth.modifiers.new('毛毡圆角','BEVEL');bevel.width=.00085;bevel.segments=4
 bpy.context.view_layer.objects.active=tooth;bpy.ops.object.modifier_apply(modifier=bevel.name);groom(tooth,700,.0006,WF,100+k,.2,.000018,.7)

for name,u,v,radius in [('左',72,76,.0094),('右',174,80,.0102)]:
 hx=(hat_y(u+1,v)-hat_y(u-1,v))/.002;hz=(hat_y(u,v-1)-hat_y(u,v+1))/.002;n=Vector((hx,-1,hz)).normalized();base=P(u,v,hat_y(u,v))
 for suffix,off,r,thick,material in [('细边',.0021,radius+.0003,.0013,EYEEDGE),('黑眼',.0032,radius,.0024,BLACK)]:
  ob=ell('帽子'+name+suffix,base+n*off,(r,thick,r),material,'hat');ob.rotation_euler=n.to_track_quat('Y','Z').to_euler()
for j in range(3):
 points=[]
 for t in np.linspace(0,1,14):
  u=181+8*t;v=105+j*9+2.5*math.sin(t*math.pi);points.append(P(u,v,hat_y(u,v)-.0017))
 curve('右侧柔软绣鳃 %d'%j,points,.0011,DARKGRAY,'hat')
fin,_=pillow('顶部歪软背鳍',[(135,38),(136,29),(145,20),(153,17),(158,19),(158,25),(156,35),(160,43)],(148,31),.025,.006,.006,GRAY,'hat');groom(fin,12000,.0017,GF,180,.5,.000024,.7)
for name,out,cent in [('左',[(64,101),(49,108),(38,120),(35,127),(43,130),(62,127)],(51,120)),('右',[(187,102),(204,111),(219,122),(231,134),(228,137),(211,136),(192,131)],(207,124))]:
 o,_=pillow(name+'侧面软鳍',out,cent,.024,.007,.007,GRAY,'hat');groom(o,15000,.0017,GF,186,.5,.000024,.7)

wings=[('左',[(52,155),(40,163),(32,181),(28,198),(30,209),(34,213),(40,205),(45,190),(53,181),(59,166)],(43,180),209),('右',[(181,158),(194,162),(207,176),(217,192),(220,208),(218,219),(213,222),(207,214),(204,225),(198,223),(194,216),(188,220),(183,212),(180,196),(173,180),(174,168)],(195,186),207)]
for name,outline,center,cut in wings:
 o,_=pillow(name+'翅膀 · 软布连体羽片',outline,center,-.038,.017,.010,YELLOW,'wing');o.data.materials.append(GRAY)
 for poly in o.data.polygons:
  if 286-poly.center.z*1000>cut:poly.material_index=1
 groom(o,70000,.0058,YF,200,.86,.000025,.62,lambda p:286-p[:,2]*1000<cut)
 groom(o,24000,.0020,GF,203,.7,.000024,.66,lambda p:286-p[:,2]*1000>=cut-.4)

# Paws: integrated soft backs with three toe lobes and shallow stitched creases.
for name,cx,cy in [('左',81,268),('右',155,274)]:
 pieces=[ell(name+'脚背',P(cx,cy-4,-.012),(.020,.020,.011),PINK,'feet')]
 for j in (-1,0,1):pieces.append(ell(name+'柔软脚趾',P(cx+j*12.6,cy+1.0+abs(j)*.4,-.020),(.0087,.019,.010),PINK,'feet'))
 bpy.ops.object.select_all(action='DESELECT')
 for ob in pieces:ob.select_set(True)
 bpy.context.view_layer.objects.active=pieces[0];bpy.ops.object.join();paw=bpy.context.object;paw.name=name+'脚 · 三瓣绒布脚套'
 mod=paw.modifiers.new('软脚趾融合','REMESH');mod.mode='VOXEL';mod.voxel_size=.0007;bpy.ops.object.modifier_apply(modifier=mod.name)
 mod=paw.modifiers.new('柔化脚趾','SMOOTH');mod.factor=.55;mod.iterations=3;bpy.ops.object.modifier_apply(modifier=mod.name)
 for poly in paw.data.polygons:poly.use_smooth=True
 groom(paw,32000,.0012,PF,222,.3,.000022,.7)
 if name=='左':
  paw.location.y+=.035;paw.location.z-=.006
  furry=bpy.data.objects.get(paw.name+' / 绒毛')
  if furry:furry.location.y+=.035;furry.location.z-=.006
ell('左脚 · 薄软鞋底',P(81,285.4,.019),(.016,.018,.0007),SOLE,'feet')
ell('右脚 · 薄软鞋底',P(155,285.4,-.015),(.016,.018,.0007),SOLE,'feet')
# Pack the actual reference inside the editable scene.
im=bpy.data.images.load(str(ROOT/'reference.png'));im.name='原始参考图';im.use_fake_user=True;im.pack()
sc.unit_settings.system='METRIC';sc.unit_settings.length_unit='MILLIMETERS'
# Two large photographic softboxes, restrained fill and neutral white background.
bpy.ops.mesh.primitive_plane_add(size=200);floor=bpy.context.object;floor.name='摄影地面';floor.data.materials.append(FLOOR);floor.location.z=-.001;floor.is_shadow_catcher=True;floor.visible_glossy=False
world=bpy.data.worlds.new('柔和环境');sc.world=world;world.use_nodes=True;world.node_tree.nodes['Background'].inputs[0].default_value=(1,1,1,1);world.node_tree.nodes['Background'].inputs[1].default_value=.25
for name,loc,power,size in [('左上柔光',(-.25,-.35,.48),4.5,.26),('右侧补光',(.27,-.18,.30),1.3,.30),('后侧毛边光',(.15,.20,.39),2,.25)]:
 d=bpy.data.lights.new(name,'AREA');d.energy=power;d.shape='DISK';d.size=size;o=bpy.data.objects.new(name,d);cols['studio'].objects.link(o);o.location=loc;o.rotation_euler=(Vector((0,0,.14))-o.location).to_track_quat('-Z','Y').to_euler()
d=bpy.data.cameras.new('参考正面相机');cam=bpy.data.objects.new(d.name,d);cols['studio'].objects.link(cam);cam.location=(.035,-1,.286);cam.rotation_euler=(Vector((0,0,.142))-cam.location).to_track_quat('-Z','Y').to_euler();d.type='ORTHO';d.ortho_scale=.302;sc.camera=cam
prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
for dev in prefs.devices:dev.use=dev.type=='OPTIX'
sc.render.engine='CYCLES';sc.cycles.device='GPU';sc.cycles.samples=96 if MODE=='final' else 40;sc.cycles.use_denoising=True;sc.cycles.adaptive_threshold=.025;sc.cycles.max_bounces=8
sc.render.resolution_x=1800 if MODE=='final' else 1100;sc.render.resolution_y=sc.render.resolution_x;sc.render.resolution_percentage=100;sc.render.image_settings.file_format='PNG';sc.render.image_settings.color_mode='RGBA';sc.render.film_transparent=True
sc.view_settings.view_transform='AgX';sc.view_settings.look='AgX - Medium High Contrast';sc.view_settings.exposure=-.15
sc.use_nodes=True;nt=sc.node_tree;nt.nodes.clear();r=nt.nodes.new('CompositorNodeRLayers');a=nt.nodes.new('CompositorNodeAlphaOver');a.inputs[1].default_value=(8,8,8,1);nt.links.new(r.outputs['Image'],a.inputs[2]);out=nt.nodes.new('CompositorNodeComposite');nt.links.new(a.outputs[0],out.inputs[0])
for screen in bpy.data.screens:
 for ar in screen.areas:
  if ar.type=='VIEW_3D':ar.spaces.active.region_3d.view_perspective='CAMERA';ar.spaces.active.overlay.show_overlays=False
# Both render poses use the same editable model, with a single foot controller.
lefts=[o for o in cols['feet'].objects if o.name.startswith('左')]
pivot=bpy.data.objects.new('左脚 · 小步控制',None);cols['feet'].objects.link(pivot);pivot.location=P(81,274,.01)
bpy.context.view_layer.update()
for ob in lefts:
 wm=ob.matrix_world.copy();ob.parent=pivot;ob.matrix_world=wm
rest=pivot.location.copy()
for frame,dy,dz,rot in [(1,0,0,0),(24,-.052,.020,-10),(48,0,0,0)]:
 pivot.location=rest+Vector((0,dy,dz));pivot.rotation_euler[0]=math.radians(rot);pivot.keyframe_insert('location',frame=frame);pivot.keyframe_insert('rotation_euler',frame=frame)
sc.frame_start=1;sc.frame_end=48;sc.frame_set(1)
sc.render.filepath=str(OUT/('standing.png' if MODE=='final' else MODE+'.png'))
side=sc.copy();side.name='02 原图轮廓重建 · 小步抬脚';sidecam=cam.copy();sidecam.data=cam.data.copy();sidecam.name='侧视相机';cols['studio'].objects.link(sidecam);sidecam.location=(1.00,-.35,.286);sidecam.rotation_euler=(Vector((0,0,.142))-sidecam.location).to_track_quat('-Z','Y').to_euler();side.camera=sidecam;side.frame_set(24);side.render.filepath=str(OUT/('small-step.png' if MODE=='final' else 'side-preview.png'))
bpy.context.window.scene=sc;sc.frame_set(1);bpy.ops.object.select_all(action='DESELECT');bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'shark_duck_rebuilt.blend'));bpy.ops.render.render(write_still=True)
bpy.context.window.scene=side;side.frame_set(24);bpy.ops.render.render(write_still=True);bpy.context.window.scene=sc;sc.frame_set(1)
print('REBUILD_RENDER_COMPLETE',MODE,len(bpy.data.objects))



