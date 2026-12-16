import bpy, bmesh, math, sys, json, numpy as np
from pathlib import Path
from mathutils import Vector
ROOT=Path(__file__).resolve().parent; OUT=ROOT/'output';OUT.mkdir(exist_ok=True)
MODE=sys.argv[sys.argv.index('--')+1] if '--' in sys.argv else 'shape'
FUR=MODE!='shape'
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
sc=bpy.context.scene;sc.name='鲨鱼帽小黄鸭 · 参考建模'
cols={}
for key,name in [('body','身体与长绒'),('face','脸颊与五官'),('hat','鲨鱼软布帽'),('wing','软翅膀'),('feet','绒布脚套'),('studio','摄影棚')]:
 c=bpy.data.collections.new(name);sc.collection.children.link(c);cols[key]=c

def P(u,v,d=0):return Vector((u*.001,d,v*.001))
def uv(p):return p[0]*1000,p[2]*1000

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


# Symmetric construction from all three reference views, in millimetres.
print('BUILD_START', MODE, flush=True)
def setcolor(m, c):
 m.diffuse_color=(*c,1);m.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value=(*c,1)
setcolor(YELLOW,(.82,.61,.24));setcolor(CREAM,(.94,.78,.43));setcolor(GRAY,(.10,.095,.105))
setcolor(EYEEDGE,(.92,.92,.90));setcolor(DARKGRAY,(.008,.007,.009));setcolor(PINK,(.82,.42,.27))
BLACK.node_tree.nodes['Principled BSDF'].inputs['Roughness'].default_value=.17
BLACK.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.32
GF.node_tree.nodes.get('Color Ramp').color_ramp.elements[0].color=(.055,.052,.065,1)
GF.node_tree.nodes.get('Color Ramp').color_ramp.elements[1].color=(.145,.14,.155,1)
DARKGRAY.node_tree.nodes['Principled BSDF'].inputs['Sheen Weight'].default_value=0
DARKGRAY.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value=.03
# Curved cross-sections yield a squat, flattened belly and tucked shoulders.
profiles=np.array([(24,20,21),(29,54,40),(41,78,58),(61,92,71),(84,96,73),(106,89,66),(126,77,57),(139,68,48),(146,40,30),(150,.5,.5)],float)
def profile(z,k):
 x=profiles[:,0];y=profiles[:,k];g=np.gradient(y,x);j=min(len(x)-2,max(0,int(np.searchsorted(x,z)-1)));h=x[j+1]-x[j];t=(z-x[j])/h
 return (2*t**3-3*t*t+1)*y[j]+(t**3-2*t*t+t)*h*g[j]+(-2*t**3+3*t*t)*y[j+1]+(t**3-t*t)*h*g[j+1]
vs=[];faces=[];N=128;R=64
for j in range(R):
 z=24+126*j/(R-1);rx,ry=profile(z,1),profile(z,2)
 for i in range(N):
  a=i*math.tau/N;vs.append(P(rx*math.cos(a),z,.007+ry*.001*math.sin(a)))
for j in range(R-1):
 for i in range(N):
  a=j*N+i;b=j*N+(i+1)%N;faces.append((a,b,b+N,a+N))
faces.extend([tuple(range(N-1,-1,-1)),tuple((R-1)*N+i for i in range(N))])
body=objmesh('01 身体 · 奶黄圆肚',vs,faces,YELLOW,'body')
mod=body.modifiers.new('圆润填充体','SUBSURF');mod.levels=1;bpy.context.view_layer.objects.active=body;bpy.ops.object.modifier_apply(modifier=mod.name)
groom(body,310000,.0053,YF,19,.7,.000024,.70)
# The facial opening is broad at the cheeks, with a slightly flattened chin.
face_outline=[(0,234),(23,229),(43,216),(57,195),(62,175),(59,159),(47,149),(26,144),(0,142),(-26,144),(-47,149),(-59,159),(-62,175),(-57,195),(-43,216),(-23,229)]
FC=(0,187);FB=radial_outline(face_outline,FC)
def cheek(u,v):return .003*(math.exp(-((u-36)/21)**2-((v-174)/18)**2)+math.exp(-((u+36)/21)**2-((v-174)/18)**2))
def face_y(u,v):
 a=math.atan2(v-FC[1],u)%math.tau;t=a/math.tau*len(FB);i=int(t)%len(FB);f=t%1;edge=FB[i]*(1-f)+FB[(i+1)%len(FB)]*f;r=np.linalg.norm(np.array((u,v))-FC)/np.linalg.norm(edge-FC);dome=max(0,1-r*r)**.65
 return -.056-.023*dome-cheek(u,v)*dome
face,_=pillow('02 脸颊 · 奶油黄',face_outline,FC,-.056,.023,.035,CREAM,'face',extra=cheek)
def face_mask(p):
 u=p[:,0]*1000;z=p[:,2]*1000;keep=np.ones(len(p),bool)
 for x in (-31,31):keep&=~(((u-x)/8.8)**2+((z-191)/10)**2<1)
 keep&=~((u/11)**2+((z-179)/14)**2<1)
 return keep|(p[:,1]>-.045)
groom(face,105000,.0032,CF,28,.5,.000021,.7,face_mask)
# Two matching glossy inset eyes.
for s,label in [(-1,'左'),(1,'右')]:
 x=s*31;z=191;d=face_y(x,z);n=Vector(((face_y(x+1,z)-face_y(x-1,z))/.002,-1,(face_y(x,z+1)-face_y(x,z-1))/.002)).normalized()
 for suffix,off,depth,pad,m in [('细棕眼眶',.0006,.0013,.0007,BROWN),('亮黑眼珠',.002,.0031,0,BLACK)]:
  ob=ell('02 '+label+suffix,P(x,z,d)+n*off,(.0085+pad,depth,.0095+pad),m,'face');ob.rotation_euler=n.to_track_quat('Y','Z').to_euler()
# One continuous soft peach bill tapering down to a small golden tip.
bill_outline=[(0,195),(8,190),(12,182),(10,175),(5,169),(0,160),(-5,169),(-10,175),(-12,182),(-8,190)]
bill_sections=[(163,-.090,.15,.2),(168,-.087,3,5),(174,-.084,6.8,10),(181,-.081,10.7,13),(187,-.078,9.4,10.2),(192,-.076,5.8,5.6),(195,-.075,.15,.2)]
bv=[];bf=[];bn=64
for z,cy,rx,ry in bill_sections:
 for j in range(bn):
  t=j*math.tau/bn;bv.append(P(rx*math.cos(t),z,cy+ry*.001*math.sin(t)))
for j in range(len(bill_sections)-1):
 for i in range(bn):
  a=j*bn+i;b=j*bn+(i+1)%bn;bf.append((a,b,b+bn,a+bn))
bf.extend([tuple(range(bn-1,-1,-1)),tuple((len(bill_sections)-1)*bn+i for i in range(bn))])
bill=objmesh('02 嘴喙 · 蜜桃渐变',bv,bf,BEAK,'face');sm=bill.modifiers.new('柔和喙尖','SUBSURF');sm.levels=2;sm.render_levels=2
nt=BEAK.node_tree;geo=nt.nodes.new('ShaderNodeNewGeometry');sep=nt.nodes.new('ShaderNodeSeparateXYZ');mr=nt.nodes.new('ShaderNodeMapRange');mr.inputs['From Min'].default_value=.164;mr.inputs['From Max'].default_value=.191
ramp=nt.nodes.new('ShaderNodeValToRGB');ramp.color_ramp.elements[0].color=(.95,.68,.19,1);ramp.color_ramp.elements[1].color=(.95,.36,.21,1);ramp.color_ramp.elements.new(.48).color=(.96,.52,.23,1)
nt.links.new(geo.outputs['Position'],sep.inputs[0]);nt.links.new(sep.outputs['Z'],mr.inputs[0]);nt.links.new(mr.outputs[0],ramp.inputs[0]);nt.links.new(ramp.outputs[0],nt.nodes['Principled BSDF'].inputs['Base Color'])
# Hollow hood: front annulus and curved back with a connected inner lining.
HC=(0,198);HO=[(0,271),(31,265),(56,249),(74,225),(82,196),(82,167),(76,144),(53,137),(0,134),(-53,137),(-76,144),(-82,167),(-82,196),(-74,225),(-56,249),(-31,265)]
outer=radial_outline(HO,HC);inner=radial_outline(face_outline,HC);N=len(outer)
def hat_y(u,v):
 a=math.atan2(v-HC[1],u)%math.tau;t=a/math.tau*N;i=int(t)%N;f=t%1;ri=np.linalg.norm(inner[i]*(1-f)+inner[(i+1)%N]*f-HC);ro=np.linalg.norm(outer[i]*(1-f)+outer[(i+1)%N]*f-HC);rr=math.hypot(u,v-HC[1]);s=max(0,min(1,(rr-ri)/(ro-ri)))
 return -.056*(1-s)+.006*s-.018*math.sin(math.pi*s)
vs=[];faces=[];rows=32
for j in range(rows):
 t=j/(rows-1)
 for i in range(N):
  u,z=inner[i]*(1-t)+outer[i]*t;vs.append(P(u,z,-.056*(1-t)+.006*t-.018*math.sin(math.pi*t)))
for j in range(1,33):
 t=j/33
 for i in range(N):
  u,z=np.array(HC)+(outer[i]-HC)*math.cos(t*math.pi/2);vs.append(P(u,z,.006+.078*math.sin(t*math.pi/2)))
for j in range(rows+32-1):
 for i in range(N):
  a=j*N+i;b=j*N+(i+1)%N;faces.append((a,b,b+N,a+N))
# Close the last ring to a single rear pole, without degenerate repeated points.
last=(rows+32-1)*N;pole=len(vs);vs.append(P(0,198,.084))
for i in range(N):faces.append((last+i,last+(i+1)%N,pole))
hat=objmesh('03 鲨鱼帽 · 完整软布外壳',vs,faces,GRAY,'hat')
def hat_mask(p):
 u=p[:,0]*1000;z=p[:,2]*1000;keep=np.ones(len(p),bool)
 for s in (-1,1):keep&=~(((u-s*67)/10.5)**2+((z-229)/12.5)**2<1)
 return keep|(p[:,1]>.016)
groom(hat,240000,.0030,GF,77,.50,.000023,.66)
lip=curve('03 帽口 · 圆润包边',[P(u,v,-.0573) for u,v in inner[::3]],.0022,GRAY,'hat',True)
bpy.ops.object.select_all(action='DESELECT');lip.select_set(True);bpy.context.view_layer.objects.active=lip;bpy.ops.object.convert(target='MESH');groom(lip,15000,.0015,GF,98,.3,.000022,.66)
# Puffy felt teeth; no thin triangular sheets.
angles=np.r_[np.linspace(.27,math.pi-.27,11),np.linspace(math.pi+.36,math.tau-.36,11)]
for k,a in enumerate(angles):
 ix=a/math.tau*N;i=int(ix)%N;f=ix%1;uv0=inner[i]*(1-f)+inner[(i+1)%N]*f;tangent=inner[(i+2)%N]-inner[(i-2)%N];tangent/=np.linalg.norm(tangent);inward=np.array(HC)-uv0;inward/=np.linalg.norm(inward)
 upper=uv0[1]>HC[1];le=8.8 if upper else 6.5;w=5.2 if upper else 4.8
 shape=[uv0+tangent*w-inward*1.3,uv0+tangent*w*.85+inward*2,uv0+tangent*w*.42+inward*(le*.83),uv0+inward*le,uv0-tangent*w*.42+inward*(le*.83),uv0-tangent*w*.85+inward*2,uv0-tangent*w-inward*1.3]
 cent=uv0+inward*le*.35
 tooth,_=pillow('03 厚毛毡牙齿 %02d'%k,shape,cent,-.058,.0024,.0014,WHITE,'hat',rows=12)
 for vert in tooth.data.vertices:
  u,z=vert.co.x*1000,vert.co.z*1000;vert.co.y+=min(0,face_y(u,z)-.0015+.058)
 groom(tooth,650,.00065,WF,120+k,.16,.000016,.7)
# Eyes are placed along the hood's local surface normal.
for s,label in [(-1,'左'),(1,'右')]:
 u,z=s*67,229;n=Vector(((hat_y(u+1,z)-hat_y(u-1,z))/.002,-1,(hat_y(u,z+1)-hat_y(u,z-1))/.002)).normalized();base=P(u,z,hat_y(u,z))
 for suffix,off,r,thick,m in [('白色眼圈',.0019,.0130,.0016,EYEEDGE),('黑色眼睛',.0031,.0115,.0027,BLACK)]:
  ob=ell('03 鲨鱼'+label+suffix,base+n*off,(r,thick,r),m,'hat');ob.rotation_euler=n.to_track_quat('Y','Z').to_euler()
 for j in range(3):
  pts=[]
  for t in np.linspace(0,1,15):
   u=s*(66+9*t);z=209-j*10-2.5*math.sin(t*math.pi);pts.append(P(u,z,hat_y(u,z)-.004))
  curve('03 '+label+'侧刺绣鳃 %d'%(j+1),pts,.00125,DARKGRAY,'hat')
# Dorsal fin lies in the sagittal plane, broad in side view and slim in front.
fin,_=pillow('03 鲨鱼背鳍',[(0,262),(5,280),(17,296),(25,299),(29,295),(29,277),(38,263)],(20,278),0,.007,.007,GRAY,'hat',rows=22)
# Pillow was made in XZ; map its lateral dimension to depth.
for v in fin.data.vertices:
 xx,yy,zz=v.co;d=xx-.010;v.co=(yy*.574+d*.819,-yy*.819+d*.574+.025,zz)
fin.data.update()
bm=bmesh.new();bm.from_mesh(fin.data);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(fin.data);bm.free();fin.data.update()
groom(fin,22000,.0028,GF,180,.45,.000024,.72)
for s,label in [(-1,'左'),(1,'右')]:
 outline=[(s*x,z) for x,z in [(75,200),(90,194),(106,180),(117,165),(115,161),(100,163),(78,170)]]
 ob,_=pillow('03 '+label+'侧软鳍',outline,(s*94,178),.016,.011,.009,GRAY,'hat');groom(ob,18000,.0024,GF,186,.5,.000024,.7)
# Independent draped plush wings with rounded feather tips.
wingoutline=[(70,143),(83,142),(96,130),(104,112),(109,93),(108,82),(104,76),(99,78),(96,73),(91,74),(87,81),(83,78),(78,83),(75,98),(68,119)]
for s,label in [(-1,'左'),(1,'右')]:
 outline=[(s*x,z) for x,z in wingoutline];ob,_=pillow('04 '+label+'翅膀',outline,(s*89,111),-.030,.022,.014,YELLOW,'wing');ob.data.materials.append(GRAY)
 for poly in ob.data.polygons:
  z=poly.center.z*1000;x=abs(poly.center.x*1000);cut=88+1.5*math.cos((x-90)*.6)
  if z<cut:poly.material_index=1
 groom(ob,62000,.0047,YF,202,.9,.000024,.62,lambda p:p[:,2]*1000>=88)
 groom(ob,18000,.0023,GF,203,.6,.000024,.66,lambda p:p[:,2]*1000<88.7)
# Three toe lobes blend into each little peach foot.
for s,label in [(-1,'左'),(1,'右')]:
 cx=s*40;pieces=[ell(label+'脚背',P(cx,15,-.010),(.023,.024,.014),PINK,'feet')]
 for j in (-1,0,1):pieces.append(ell(label+'脚趾',P(cx+j*13,9.5,-.026),(.0092,.020,.0095),PINK,'feet'))
 bpy.ops.object.select_all(action='DESELECT')
 for ob in pieces:ob.select_set(True)
 bpy.context.view_layer.objects.active=pieces[0];bpy.ops.object.join();paw=bpy.context.object;paw.name='05 '+label+'脚 · 三瓣软脚趾'
 mod=paw.modifiers.new('脚趾柔和融合','REMESH');mod.mode='VOXEL';mod.voxel_size=.0006;bpy.ops.object.modifier_apply(modifier=mod.name)
 mod=paw.modifiers.new('圆润脚套','SMOOTH');mod.factor=.6;mod.iterations=4;bpy.ops.object.modifier_apply(modifier=mod.name)
 for f in paw.data.polygons:f.use_smooth=True
 groom(paw,26000,.0013,PF,222,.25,.000022,.7)
 for j in (-1,0,1):ell('05 '+label+'薄鞋底 '+str(j),P(cx+j*13,1.1,-.026),(.0083,.017,.0008),SOLE,'feet')
# Preserve the exact user reference in the native Blender project.
im=bpy.data.images.load(str(ROOT/'reference.png'));im.name='用户参考 · 鲨鱼帽小黄鸭三视图';im.use_fake_user=True;im.pack()
sc.unit_settings.system='METRIC';sc.unit_settings.length_unit='MILLIMETERS'
for key,title in [('body','01 身体'),('face','02 脸部与五官'),('hat','03 鲨鱼帽与细节'),('wing','04 翅膀'),('feet','05 脚'),('studio','07 摄影棚与相机')]:cols[key].name=title
furcol=bpy.data.collections.new('06 绒毛 · 渲染显示');sc.collection.children.link(furcol)
for ob in list(sc.objects):
 if ob.type=='CURVES':
  for c in list(ob.users_collection):c.objects.unlink(ob)
  furcol.objects.link(ob)
# White studio.
bpy.ops.mesh.primitive_plane_add(size=200);floor=bpy.context.object;floor.name='摄影地面';floor.data.materials.append(FLOOR);floor.location.z=-.001;floor.is_shadow_catcher=True;floor.visible_glossy=False
for c in list(floor.users_collection):c.objects.unlink(floor)
cols['studio'].objects.link(floor)
world=bpy.data.worlds.new('柔和白色摄影环境');sc.world=world;world.use_nodes=True;world.node_tree.nodes['Background'].inputs[0].default_value=(1,1,1,1);world.node_tree.nodes['Background'].inputs[1].default_value=.25
for name,loc,power,size in [('左前大柔光',(-.35,-.4,.55),6,.3),('右前补光',(.32,-.22,.32),1.5,.3),('背面轮廓光',(.15,.25,.42),3,.25)]:
 d=bpy.data.lights.new(name,'AREA');d.energy=power;d.shape='DISK';d.size=size;ob=bpy.data.objects.new(name,d);cols['studio'].objects.link(ob);ob.location=loc;ob.rotation_euler=(Vector((0,0,.15))-ob.location).to_track_quat('-Z','Y').to_euler()
cameras=[]
for name,loc in [('正面',(0,-1,.250)),('四分之三',(.50,-.86,.255)),('侧面',(.94,-.34,.245))]:
 d=bpy.data.cameras.new(name);cam=bpy.data.objects.new(name,d);cols['studio'].objects.link(cam);cam.location=loc;cam.rotation_euler=(Vector((0,0,.15))-cam.location).to_track_quat('-Z','Y').to_euler();d.type='ORTHO';d.ortho_scale=.337;cameras.append(cam)
sc.camera=cameras[1]
sc.render.engine='CYCLES';sc.cycles.samples=64 if FUR else 24;sc.cycles.use_denoising=True;sc.cycles.adaptive_threshold=.035;sc.cycles.max_bounces=8
prefs=bpy.context.preferences.addons['cycles'].preferences
try:
 prefs.compute_device_type='OPTIX';prefs.get_devices();gpu=any(dev.type=='OPTIX' for dev in prefs.devices)
 for dev in prefs.devices:dev.use=dev.type=='OPTIX' if gpu else dev.type=='CPU'
except Exception:gpu=False
sc.cycles.device='GPU' if gpu else 'CPU';print('DEVICE',sc.cycles.device,flush=True)
sc.render.resolution_x=1500 if FUR else 900;sc.render.resolution_y=sc.render.resolution_x;sc.render.resolution_percentage=100;sc.render.image_settings.file_format='PNG';sc.render.image_settings.color_mode='RGBA';sc.render.film_transparent=True
sc.view_settings.view_transform='AgX';sc.view_settings.look='AgX - Medium High Contrast';sc.view_settings.exposure=-.15
sc.use_nodes=True;nt=sc.node_tree;nt.nodes.clear();r=nt.nodes.new('CompositorNodeRLayers');a=nt.nodes.new('CompositorNodeAlphaOver');a.inputs[1].default_value=(8,8,8,1);nt.links.new(r.outputs['Image'],a.inputs[2]);out=nt.nodes.new('CompositorNodeComposite');nt.links.new(a.outputs[0],out.inputs[0])
notes=bpy.data.texts.new('模型使用说明');notes.write('鲨鱼帽小黄鸭 · 按用户三视图重新建模\n\n各部件按集合分别组织，可直接选择和编辑。\n06 绒毛集合：原生 Hair Curves；默认隐藏视口，渲染显示。\n相机：正面、四分之三、侧面。按小键盘 0 进入相机视图。\n原始参考图已打包，可在图像编辑器中选择。\n约 300 mm 高，仅为示意比例；这是外观模型。\n')
for screen in bpy.data.screens:
 for ar in screen.areas:
  if ar.type=='VIEW_3D':
   sp=ar.spaces.active;sp.shading.type='SOLID';sp.shading.color_type='MATERIAL';sp.shading.light='STUDIO';sp.shading.show_cavity=True;sp.overlay.show_overlays=False;sp.region_3d.view_perspective='CAMERA';sp.region_3d.view_camera_zoom=0;sp.clip_start=.001
bpy.ops.object.select_all(action='DESELECT');furcol.hide_viewport=True;furcol.hide_render=False
sc['description']='Editable symmetric plush model modeled from user reference';sc['illustrative_height_mm']=300
sc.render.filepath=str(OUT/('three-quarter.png' if FUR else 'shape.png'))
bpy.ops.wm.save_as_mainfile(filepath=str(OUT/('shark_duck.blend' if FUR else 'shape.blend')),compress=True)
print('MODEL_SAVED',len(sc.objects),flush=True)
for cam,filename in [(cameras[1],'three-quarter'),(cameras[0],'front'),(cameras[2],'side')]:
 if not FUR and filename!='three-quarter':continue
 sc.camera=cam;sc.render.filepath=str(OUT/((filename if FUR else 'shape')+'.png'));bpy.ops.render.render(write_still=True)
sc.camera=cameras[1];print('RENDER_COMPLETE',MODE,flush=True)



