"""Editable chick exterior, modelled locally in Blender. No simulation claims."""
import bpy, bmesh, math, random, json
from pathlib import Path
from mathutils import Vector
HERE=Path(__file__).resolve().parent;OUT=HERE/'output';OUT.mkdir(exist_ok=True)
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
for c in list(bpy.data.collections):
 if c.users==0:bpy.data.collections.remove(c)
scene=bpy.context.scene;scene.name='01 小鸡 · 鲨鱼帽'
collections={}
for name in ['01 小鸡身体','02 脸与五官','03 左翅膀','04 右翅膀','05 左脚','06 右脚','07 鲨鱼帽 · 可隐藏','08 小鸡冠毛 · 脱帽用','09 摄影棚']:
 c=bpy.data.collections.new(name);scene.collection.children.link(c);collections[name[:2]]=c

def put(obj,name,mat,group):
 obj.name=name
 for c in list(obj.users_collection):c.objects.unlink(obj)
 collections[group].objects.link(obj)
 if mat:obj.data.materials.append(mat)
 return obj

def material(name,color,rough=.7,plush=False):
 m=bpy.data.materials.new(name);m.diffuse_color=(*color,1);m.use_nodes=True
 p=m.node_tree.nodes.get('Principled BSDF');p.inputs['Base Color'].default_value=(*color,1);p.inputs['Roughness'].default_value=rough
 if plush:
  p.inputs['Sheen Weight'].default_value=.25;p.inputs['Sheen Roughness'].default_value=.8
  n=m.node_tree.nodes.new('ShaderNodeTexNoise');n.inputs['Scale'].default_value=220;n.inputs['Detail'].default_value=2.5
  b=m.node_tree.nodes.new('ShaderNodeBump');b.inputs['Strength'].default_value=.19;b.inputs['Distance'].default_value=.00025
  m.node_tree.links.new(n.outputs['Fac'],b.inputs['Height']);m.node_tree.links.new(b.outputs['Normal'],p.inputs['Normal'])
 return m
bodymat=material('绒毛 · 奶黄色',(.89,.64,.25),.83,True)
facemat=material('绒毛 · 奶油脸颊',(.98,.82,.48),.85,True)
furmat=material('细绒 · 柔金色',(.96,.76,.39),.9)
facefur=material('细绒 · 象牙黄',(.99,.88,.59),.9)
peach=material('嘴 · 柔桃色',(.91,.38,.22),.47)
footmat=material('脚套 · 蜜桃绒',(.96,.47,.30),.85,True)
footfur=material('脚套细绒',(.99,.59,.39),.9)
solemat=material('脚底 · 软黑胶',(.028,.023,.021),.74)
eyemat=material('眼睛 · 深棕玻璃',(.006,.009,.012),.115)
eyemat.node_tree.nodes['Principled BSDF'].inputs['Coat Weight'].default_value=.4
whitemat=material('暖白',(.99,.98,.92),.4)
rimmat=material('眼眶 · 暖米色',(.70,.41,.18),.78,True)
blush=material('脸颊 · 浅杏色',(.94,.63,.33),.86,True)
gray=material('鲨鱼帽 · 灰绒布',(.245,.27,.30),.86,True)
grayfur=material('鲨鱼帽 · 短绒',(.32,.35,.38),.9)
trimat=material('帽沿 · 灰米色绒边',(.55,.53,.48),.8,True)
gillmat=material('鳃线 · 灰色刺绣',(.13,.145,.16),.88)
teethmat=material('牙齿 · 象牙白软布',(.95,.91,.81),.78,True)
floormat=material('摄影棚 · 暖白',(.86,.87,.88),.64)


def smooth(obj):
 for p in obj.data.polygons:p.use_smooth=True
 return obj

def sphere(name,center,radii,mat,group,segments=64,rings=40):
 bpy.ops.mesh.primitive_uv_sphere_add(segments=segments,ring_count=rings,location=center)
 o=bpy.context.object;o.scale=radii;bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
 return smooth(put(o,name,mat,group))

def meshobj(name,vertices,faces,mat,group):
 m=bpy.data.meshes.new(name+' Mesh');m.from_pydata(vertices,[],faces);m.update()
 o=bpy.data.objects.new(name,m);collections[group].objects.link(o);m.materials.append(mat)
 return smooth(o)

def path(name,points,radius,mat,group,closed=False):
 c=bpy.data.curves.new(name,'CURVE');c.dimensions='3D';c.resolution_u=16;c.bevel_depth=radius;c.bevel_resolution=3
 s=c.splines.new('BEZIER');s.bezier_points.add(len(points)-1)
 for p,v in zip(s.bezier_points,points):p.co=v;p.handle_left_type='AUTO';p.handle_right_type='AUTO'
 s.use_cyclic_u=closed
 o=bpy.data.objects.new(name,c);collections[group].objects.link(o);c.materials.append(mat);return o

def hairs(name,center,radii,count,length,mat,group,seed,accept=None,rotate_x=0):
 rng=random.Random(seed)
 curve=bpy.data.curves.new(name,'CURVE');curve.dimensions='3D';curve.resolution_u=1;curve.bevel_depth=.000095;curve.bevel_resolution=0;curve.resolution_u=1
 for i in range(count):
  z=rng.uniform(-1,1);a=rng.uniform(0,math.tau);rr=math.sqrt(1-z*z)
  n=Vector((rr*math.cos(a),rr*math.sin(a),z))
  pos=Vector((n.x*radii[0],n.y*radii[1],n.z*radii[2]))
  if accept and not accept(pos,n):continue
  normal=Vector((n.x/radii[0],n.y/radii[1],n.z/radii[2])).normalized()
  tangent=normal.cross(Vector((0,0,1)))
  if tangent.length<.01:tangent=Vector((1,0,0))
  tangent.normalize();tangent*=rng.uniform(-.55,.55)
  le=length*rng.uniform(.55,1.15)
  s=curve.splines.new('POLY');s.points.add(2)
  for j,t in enumerate((0,.55,1)):
   v=pos+normal*(le*t)+tangent*(le*t*t)
   if rotate_x:
    v=Vector((v.x,v.y*math.cos(rotate_x)-v.z*math.sin(rotate_x),v.y*math.sin(rotate_x)+v.z*math.cos(rotate_x)))
   v+=Vector(center);s.points[j].co=(*v,1);s.points[j].radius=(1,.6,.03)[j]
 o=bpy.data.objects.new(name,curve);collections[group].objects.link(o);curve.materials.append(mat)
 o['type']='Editable short-fur curves; not cloth or fur simulation'
 return o

# Plush revision: direct native hair curves, carefully shaped cloth opening.
import numpy as np, sys, datetime
MODE=sys.argv[sys.argv.index('--')+1] if '--' in sys.argv else 'preview'
scene.name='01 原图对照 · 站立'

def tint(mat,c,rough=None):
 p=mat.node_tree.nodes.get('Principled BSDF');p.inputs['Base Color'].default_value=(*c,1);mat.diffuse_color=(*c,1)
 if rough is not None:p.inputs['Roughness'].default_value=rough
 return mat
for mat,c in [(bodymat,(.65,.43,.13)),(facemat,(.9,.73,.4)),(gray,(.047,.050,.054)),(trimat,(.071,.074,.078)),(peach,(.92,.44,.28)),(footmat,(.66,.29,.16)),(teethmat,(.92,.9,.82)),(gillmat,(.06,.064,.065))]:tint(mat,c)
eye_node=eyemat.node_tree.nodes['Principled BSDF'];eye_node.inputs['Specular IOR Level'].default_value=.28;eye_node.inputs['Coat Weight'].default_value=.08

def hair_material(name,low,high):
 m=bpy.data.materials.new(name);m.use_nodes=True;nt=m.node_tree;nt.nodes.clear()
 out=nt.nodes.new('ShaderNodeOutputMaterial');hair=nt.nodes.new('ShaderNodeBsdfHairPrincipled');hair.parametrization='COLOR'
 hair.inputs['Roughness'].default_value=.52;hair.inputs['Radial Roughness'].default_value=.6
 hair.inputs['IOR'].default_value=1.46
 info=nt.nodes.new('ShaderNodeHairInfo');ramp=nt.nodes.new('ShaderNodeValToRGB')
 ramp.color_ramp.elements[0].color=(*low,1);ramp.color_ramp.elements[1].color=(*high,1)
 nt.links.new(info.outputs['Random'],ramp.inputs['Fac']);nt.links.new(ramp.outputs['Color'],hair.inputs['Color']);nt.links.new(hair.outputs[0],out.inputs['Surface'])
 return m
bodyhair=hair_material('长绒 · 奶油金色纤维',(.67,.40,.08),(.96,.68,.24))
facehair=hair_material('脸绒 · 淡奶油纤维',(.77,.61,.32),(.98,.88,.58))
hathair=hair_material('帽绒 · 杂灰短纤维',(.020,.023,.026),(.075,.080,.085))
foothair=hair_material('脚绒 · 柔蜜桃',(.57,.24,.12),(.88,.48,.29))
whitehair=hair_material('软牙 · 象牙白纤维',(.8,.76,.65),(.99,.97,.88))

# Sample actual mesh surfaces, then comb each curve along the surface and downward.
def groom(obj,count,length,mat,seed=1,down=.85,width=.000055,variation=.35,lift=.50):
 bpy.context.view_layer.update();mesh=obj.data;mesh.calc_loop_triangles()
 v=np.array([v.co[:] for v in mesh.vertices],dtype=np.float64)
 vn=np.array([v.normal[:] for v in mesh.vertices],dtype=np.float64)
 tri=np.array([t.vertices[:] for t in mesh.loop_triangles],dtype=np.int32)
 area=np.linalg.norm(np.cross(v[tri[:,1]]-v[tri[:,0]],v[tri[:,2]]-v[tri[:,0]]),axis=1)
 rng=np.random.default_rng(seed)
 cluster=6 if length>.007 else 1
 guides=(count+cluster-1)//cluster;gid=np.arange(count)//cluster
 ids=rng.choice(len(tri),guides,p=area/area.sum());ix=tri[ids]
 uv=rng.random((guides,2));su=np.sqrt(uv[:,0]);gw=np.stack([1-su,su*(1-uv[:,1]),su*uv[:,1]],axis=1)
 uv=rng.random((count,2));su=np.sqrt(uv[:,0]);cw=np.stack([1-su,su*(1-uv[:,1]),su*uv[:,1]],axis=1)
 mix=.60 if length>.007 else 1.0;w=gw[gid]*(1-mix)+cw*mix
 roots=(v[ix[gid]]*w[:,:,None]).sum(axis=1);groot=(v[ix]*gw[:,:,None]).sum(axis=1)
 norm=(vn[ix[gid]]*w[:,:,None]).sum(axis=1)
 world=np.array(obj.matrix_world,dtype=np.float64);rot=world[:3,:3]
 roots=roots@rot.T+world[:3,3];groot=groot@rot.T+world[:3,3]
 norm=norm@np.linalg.inv(rot);norm/=np.maximum(np.linalg.norm(norm,axis=1,keepdims=True),1e-8)
 gravity=np.tile([0.,0.,-1.],(count,1));tang=gravity-norm*(gravity*norm).sum(axis=1,keepdims=True)
 tang/=np.maximum(np.linalg.norm(tang,axis=1,keepdims=True),1e-8)
 side=np.cross(norm,tang);side/=np.maximum(np.linalg.norm(side,axis=1,keepdims=True),1e-8)
 glength=length*np.clip(rng.normal(1,variation,guides),.45,1.55)
 glength*=np.where(rng.random(guides)<.55,.80,1.10)
 lengths=glength[gid]*rng.uniform(.87,1.12,count)
 if obj.name.startswith('身体'):lengths*=1-.35*np.clip((-norm[:,2]-.60)/.40,0,1)
 phase=rng.uniform(0,math.tau,guides)[gid]+rng.normal(0,.12,count)
 sway=rng.normal(0,.12,guides)[gid]+rng.normal(0,.045,count)
 coherent=.13*np.sin(roots[:,1]*180+roots[:,2]*100)+.05*np.sin(roots[:,1]*240-roots[:,2]*330)
 roots_offset=roots-groot[gid];pts=[];K=8
 for t in np.linspace(0,1,K):
  outward=lift*math.sin(t*math.pi*.48)
  sweep=down*(.38*t+.62*t*t)
  wave=(.050*np.sin(t*math.tau*.75+phase)-.050*np.sin(phase))*t+(sway+coherent)*t*t
  p=roots+norm*(lengths*outward)[:,None]+tang*(lengths*sweep)[:,None]+side*(lengths*wave)[:,None]
  p-=roots_offset*((.30 if cluster>1 else 0)*t**1.5)
  p[:,2]=np.maximum(p[:,2],.003);pts.append(p)
 pos=np.stack(pts,axis=1).astype(np.float32)
 data=bpy.data.hair_curves.new(obj.name+' · 弯曲绒束');data.add_curves([K]*count)
 data.attributes['position'].data.foreach_set('vector',pos.reshape(-1))
 radius=data.attributes.new('radius','FLOAT','POINT')
 rs=width*rng.uniform(.65,1.30,count)[:,None]*np.array([.8,1,.98,.89,.75,.54,.29,.035])[None,:]
 radius.data.foreach_set('value',rs.astype(np.float32).reshape(-1))
 tintattr=data.attributes.new('tuft_tint','FLOAT','CURVE');tintattr.data.foreach_set('value',rng.uniform(.0,1.0,guides)[gid].astype(np.float32))
 data.materials.append(mat);o=bpy.data.objects.new(obj.name+' · 成束绒毛',data);obj.users_collection[0].objects.link(o)
 o['毛发根数']=count;o['绒束数']=guides;o['基础毛长_mm']=length*1000
 return o
def recalc(obj):
 bm=bmesh.new();bm.from_mesh(obj.data);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(obj.data);bm.free();return obj

def mesh_curve(obj):
 bpy.context.view_layer.objects.active=obj;bpy.ops.object.select_all(action='DESELECT');obj.select_set(True)
 bpy.ops.object.convert(target='MESH');return bpy.context.object

BODY=Vector((-.007,0,.108));BR=Vector((.085,.101,.080))
HEAD=Vector((.015,0,.228));HR=Vector((.049,.075,.059))
HC=Vector((-.012,0,.240));R=Vector((.084,.088,.078))
body=sphere('身体 · 矮圆棉花肚',BODY,BR,bodymat,'01',96,64)
groom(body,340000,.010,bodyhair,17,.82,.000044,.30,.68)
head=sphere('脸 · 小圆脸颊',HEAD,HR,facemat,'02',96,64)
groom(head,120000,.0026,facehair,23,.56,.000033,.27,.60)
for sign,label in [(1,'左'),(-1,'右')]:
 y=sign*.035;z=.238
 x=HEAD.x+HR.x*math.sqrt(1-(y/HR.y)**2-((z-HEAD.z)/HR.z)**2)
 sphere(label+'眼 · 细棕边',(x+.001,y,z),(.004,.0104,.0112),rimmat,'02')
 sphere(label+'眼 · 黑亮圆眼',(x+.0045,y,z),(.0054,.0100,.0106),eyemat,'02')
# Small beak with a rounded peach upper piece and a yellow lower tip.
verts=[];faces=[];N=48
rings=[(.060,.011,.011,.231),(.071,.0145,.014,.230),(.083,.010,.011,.223),(.093,.0038,.004,.215),(.095,.00035,.0004,.211)]
for x,ry,rz,zc in rings:
 for j in range(N):
  a=j*math.tau/N;verts.append((x,ry*math.sin(a),zc+rz*math.cos(a)))
for i in range(len(rings)-1):
 for j in range(N):
  a=i*N+j;b=i*N+(j+1)%N;faces.append((a,b,b+N,a+N))
faces.extend([tuple(range(N-1,-1,-1)),tuple((len(rings)-1)*N+j for j in range(N))])
beak=recalc(meshobj('小嘴 · 蜜桃上喙',verts,faces,peach,'02'));beak.modifiers.new('软喙圆润','SUBSURF').levels=2
lower=material('下喙 · 杏黄',(.9,.58,.16),.6)
sphere('小嘴 · 下喙',(.080,0,.215),(.010,.009,.005),lower,'02')
nt=peach.node_tree;geo=nt.nodes.new('ShaderNodeNewGeometry');sep=nt.nodes.new('ShaderNodeSeparateXYZ');mapping=nt.nodes.new('ShaderNodeMapRange');mapping.inputs['From Min'].default_value=.211;mapping.inputs['From Max'].default_value=.243;ramp=nt.nodes.new('ShaderNodeValToRGB');ramp.color_ramp.elements[0].color=(.94,.67,.20,1);ramp.color_ramp.elements[1].color=(.9,.38,.23,1);nt.links.new(geo.outputs['Position'],sep.inputs[0]);nt.links.new(sep.outputs['Z'],mapping.inputs['Value']);nt.links.new(mapping.outputs[0],ramp.inputs[0]);nt.links.new(ramp.outputs['Color'],nt.nodes['Principled BSDF'].inputs['Base Color'])

for sign,label,key in [(1,'左','03'),(-1,'右','04')]:
 o=sphere(label+'翅膀 · 蓬松肩',(.019,sign*.094,.151),(.035,.018,.035),facemat,key)
 o.rotation_euler[0]=sign*.30
 groom(o,42000,.0075,bodyhair,40+sign,.95,.000040,.28,.56)
 for j in range(3):
  x=-.006+j*.018;z=.122-abs(j-1)*.003
  tip=sphere(label+'翅膀 · 灰色羽尖 '+str(j),(x,sign*.110,z),(.011,.008,.016),gray,key,48,32)
  tip.rotation_euler[0]=sign*.25;groom(tip,3200,.003,hathair,60+j+sign,.8,.000039)
  yellow=sphere(label+'翅膀 · 奶黄羽片 '+str(j),(x+.001,sign*.108,z+.015),(.012,.010,.020),facemat,key,48,32)
  yellow.rotation_euler[0]=sign*.25;groom(yellow,5000,.006,bodyhair,70+j+sign,.96,.00005)
for sign,label,key in [(1,'左','05'),(-1,'右','06')]:
 y=sign*.048
 sphere(label+'脚 · 薄软底',(.012,y,.005),(.033,.027,.003),solemat,key)
 pieces=[sphere(label+'脚 · 脚背',(.013,y,.017),(.034,.026,.014),footmat,key)]
 for j in range(3):pieces.append(sphere(label+'脚趾 '+str(j),(.038,y+(j-1)*.016,.014),(.018,.011,.011),None,key,48,32))
 bpy.ops.object.select_all(action='DESELECT')
 for ob in pieces:ob.select_set(True)
 bpy.context.view_layer.objects.active=pieces[0];bpy.ops.object.join();paw=bpy.context.object;paw.name=label+'脚 · 一体绒布脚套'
 mod=paw.modifiers.new('绒布脚趾融合','REMESH');mod.mode='VOXEL';mod.voxel_size=.0012
 bpy.ops.object.modifier_apply(modifier=mod.name)
 sm=paw.modifiers.new('脚套柔化','SMOOTH');sm.factor=.8;sm.iterations=3;bpy.ops.object.modifier_apply(modifier=sm.name)
 smooth(paw);groom(paw,16000,.0015,foothair,90+sign,.40,.000043,.25,.5)
# The brow is forward and low; the opening broadens towards the cheeks.
def opening(p):return .89-.21*math.cos(p)+.09*math.sin(p)**2

def fitted_lip(p):
 y=.070*math.sin(p)*(1-.15*math.cos(p))
 z=.175+.106*((1+math.cos(p))/2)**1.30
 face_x=HEAD.x+HR.x*math.sqrt(max(.025,1-(y/HR.y)**2-((z-HEAD.z)/HR.z)**2))
 return Vector((face_x+.0037,y,z))

def shell_point(t,p):
 t0=opening(p);u=max(0,min(1,(t-t0)/(math.pi-.002-t0)))
 raw=HC+Vector((R.x*math.cos(t),R.y*math.sin(t)*math.sin(p),R.z*math.sin(t)*math.cos(p)))
 orig=HC+Vector((R.x*math.cos(t0),R.y*math.sin(t0)*math.sin(p),R.z*math.sin(t0)*math.cos(p)))
 raw+=(fitted_lip(p)-orig)*(1-u)**3
 raw.y*=1+.007*math.sin(6*p+t)*math.sin(t)**3
 return raw

def lip_point(p):return shell_point(opening(p),p)
verts=[];faces=[];rows=56;cols=160
for i in range(rows):
 for j in range(cols):
  p=j*math.tau/cols;t=opening(p)+(math.pi-.002-opening(p))*i/(rows-1)
  verts.append(tuple(shell_point(t,p)))
for i in range(rows-1):
 for j in range(cols):
  a=i*cols+j;b=i*cols+(j+1)%cols;faces.append((a,b,b+cols,a+cols))
hood=meshobj('鲨鱼帽 · 柔软绒布帽',verts,faces,gray,'07')
groom(hood,190000,.0015,hathair,123,.42,.000024,.24,.65)
solid=hood.modifiers.new('柔软帽布厚度','SOLIDIFY');solid.thickness=.002;solid.offset=-1
rim=mesh_curve(path('鲨鱼帽 · 毛绒软包边',[lip_point(j*math.tau/160) for j in range(160)],.0036,trimat,'07',True))
groom(rim,28000,.0014,hathair,125,.38,.000025,.24,.60)
path('鲨鱼帽 · 连续白布牙根',[lip_point(j*math.tau/160)+Vector((.003,0,0)) for j in range(160)],.0022,teethmat,'07',True)
# Closely spaced, flat felt triangles sewn into the hood opening.
angles=[-1.15+i*.2555 for i in range(10)]+[1.77+i*.305 for i in range(10)]
for idx,p in enumerate(angles):
 base=lip_point(p)+Vector((.0013,0,0));inward=Vector((0,-math.sin(p),-math.cos(p))).normalized()
 tangent=(lip_point(p+.01)-lip_point(p-.01)).normalized()
 length=.0118 if math.cos(p)>0 else .0090
 vs=[];fs=[];sides=12
 for t,width,depth in [(0,.0086,.00055),(.13,.0080,.00085),(.72,.0030,.0007),(1,.00065,.00035)]:
  c=base+inward*length*t+Vector((.001*math.sin(t*math.pi),0,0))
  c.x=max(c.x,HEAD.x+HR.x*math.sqrt(max(.025,1-(c.y/HR.y)**2-((c.z-HEAD.z)/HR.z)**2))+.0042)
  for j in range(sides):
   a=j*math.tau/sides;vs.append(tuple(c+tangent*width*math.cos(a)+Vector((depth*math.sin(a),0,0))))
 for k in range(3):
  for j in range(sides):
   a=k*sides+j;b=k*sides+(j+1)%sides;fs.append((a,b,b+sides,a+sides))
 fs.extend([tuple(range(sides-1,-1,-1)),tuple(3*sides+j for j in range(sides))])
 tooth=recalc(meshobj('鲨鱼帽 · 白色软牙 %02d'%(idx+1),vs,fs,teethmat,'07'))
 mod=tooth.modifiers.new('软牙圆角','SUBSURF');mod.levels=1
 bpy.context.view_layer.objects.active=tooth;bpy.ops.object.modifier_apply(modifier=mod.name)
 groom(tooth,500,.0006,whitehair,200+idx,.30,.000023,.2,.7)

for sign,label in [(1,'左'),(-1,'右')]:
 n=Vector((.48,sign*.80,.38)).normalized();p=HC+Vector((R.x*n.x,R.y*n.y,R.z*n.z))
 normal=Vector((n.x/R.x,n.y/R.y,n.z/R.z)).normalized()
 for name,offset,r,depth,mat in [('细眼圈',.0015,.0092,.0018,whitemat),('黑眼',.003,.0090,.0029,eyemat)]:
  eye=sphere('鲨鱼帽 · '+label+name,p+normal*offset,(r,r,depth),mat,'07');eye.rotation_euler=normal.to_track_quat('Z','Y').to_euler()
 for j in range(3):
  pts=[]
  for k in range(12):
   t=k/11;x=.024-.017*t;z=.234-j*.010-.0032*math.sin(t*math.pi)
   y=sign*(R.y*math.sqrt(max(.05,1-((x-HC.x)/R.x)**2-((z-HC.z)/R.z)**2))+.0021)
   pts.append((x,y,z))
  path('鲨鱼帽 · '+label+'刺绣鳃 '+str(j),pts,.0011,gillmat,'07')

def cloth_fin(name,outline,xcenter,thickness,seed):
 vs=[(xcenter+s*thickness/2,y,z) for s in (-1,1) for y,z in outline];n=len(outline)
 fs=[tuple(range(n-1,-1,-1)),tuple(range(n,2*n))]+[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
 o=recalc(meshobj(name,vs,fs,gray,'07'))
 mod=o.modifiers.new('柔软布鳍圆角','BEVEL');mod.width=.004;mod.segments=5
 bpy.context.view_layer.objects.active=o;bpy.ops.object.modifier_apply(modifier=mod.name)
 groom(o,16000,.0015,hathair,seed,.45,.000024,.24,.62)
 return o
cloth_fin('鲨鱼帽 · 歪歪的软背鳍',[(-.018,.303),(-.004,.323),(.018,.339),(.030,.339),(.035,.329),(.031,.314),(.039,.303)],-.044,.016,250)
for sign,label in [(1,'左'),(-1,'右')]:
 cloth_fin('鲨鱼帽 · '+label+'软侧鳍',[(sign*.076,.236),(sign*.094,.228),(sign*.120,.207),(sign*.124,.199),(sign*.114,.200),(sign*.079,.209),(sign*.073,.218)],-.023,.018,260+sign)

# Place the glass buttons close to the face, aligned with its surface.
for ob in bpy.data.objects:
 if '眼 · 细棕边' in ob.name or '眼 · 黑亮圆眼' in ob.name:
  black='黑亮' in ob.name
  for v in ob.data.vertices:v.co.x*=.55 if black else .4
  ob.location.x-=.0035 if black else .0005
  n=Vector(((ob.location.x-.015)/(.049**2),ob.location.y/(.075**2),(ob.location.z-.228)/(.059**2))).normalized()
  ob.rotation_euler=n.to_track_quat('X','Z').to_euler()
 if '鲨鱼帽 · ' in ob.name and '细眼圈' in ob.name:
  ob.data.materials.clear();ob.data.materials.append(gray)

# Keep all editable shapes and groom objects together in named groups.
for key in ['01','02','03','04','05','06','07']:
 objects=list(collections[key].objects);pivot=bpy.data.objects.new(collections[key].name+' / 整组控制',None);collections[key].objects.link(pivot)
 pivot.empty_display_size=.015
 if key in ['05','06']:pivot.location=(.006,.048 if key=='05' else -.048,.022)
 bpy.context.view_layer.update()
 for obj in objects:
  world=obj.matrix_world.copy();obj.parent=pivot;obj.matrix_world=world
 if key=='06':
  rest=pivot.location.copy()
  for f,dx,dz,angle in [(1,0,0,0),(24,.032,.021,-12),(48,0,0,0)]:
   pivot.location=rest+Vector((dx,0,dz));pivot.rotation_euler[1]=math.radians(angle)
   pivot.keyframe_insert('location',frame=f);pivot.keyframe_insert('rotation_euler',frame=f)
scene.frame_set(1);scene.frame_start=1;scene.frame_end=48
im=bpy.data.images.load(str(HERE/'reference.png'));im.name='原始参考 · 毛绒鲨鱼帽';im.use_fake_user=True;im.pack()
scene.unit_settings.system='METRIC';scene.unit_settings.length_unit='MILLIMETERS'
scene['说明']='参考图外观重做；真实曲线长绒、软布帽，未进行内部机械或物理验证。'
# Soft light from one clear direction preserves the shadows between fibres.
bpy.ops.mesh.primitive_plane_add(size=200);floor=put(bpy.context.object,'白色摄影台',floormat,'09');floor.is_shadow_catcher=True;floor.visible_glossy=False
scene.world=bpy.data.worlds.new('中性柔光');scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs[0].default_value=(1,1,1,1);scene.world.node_tree.nodes['Background'].inputs[1].default_value=.4
for name,loc,power,size in [('大柔光箱',(.38,-.45,.58),8,.35),('弱补光',(.34,.45,.38),3,.50),('毛边轮廓光',(-.30,.12,.50),4,.32)]:
 d=bpy.data.lights.new(name,'AREA');d.energy=power;d.shape='DISK';d.size=size
 o=bpy.data.objects.new(name,d);collections['09'].objects.link(o);o.location=loc;o.rotation_euler=(Vector((0,0,.15))-o.location).to_track_quat('-Z','Y').to_euler()
d=bpy.data.cameras.new('相机 · 参考图站立角度');cam=bpy.data.objects.new(d.name,d);collections['09'].objects.link(cam)
cam.location=(.9,.22,.315);cam.rotation_euler=(Vector((0,0,.164))-cam.location).to_track_quat('-Z','Y').to_euler()
d.type='ORTHO';d.ortho_scale=.377;d.clip_start=.001;scene.camera=cam
prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
for dev in prefs.devices:dev.use=dev.type=='OPTIX'
scene.render.engine='CYCLES';scene.cycles.device='GPU';scene.cycles.samples=96 if MODE=='final' else 40
scene.cycles.use_denoising=True;scene.cycles.adaptive_threshold=.02
scene.cycles.max_bounces=8;scene.cycles.diffuse_bounces=4;scene.cycles.glossy_bounces=4
scene.render.resolution_x=1800 if MODE=='final' else 1000;scene.render.resolution_y=scene.render.resolution_x;scene.render.resolution_percentage=100
scene.render.image_settings.file_format='PNG';scene.render.image_settings.color_mode='RGBA';scene.render.film_transparent=True
scene.view_settings.view_transform='AgX';scene.view_settings.look='AgX - Medium High Contrast';scene.view_settings.exposure=0
scene.use_nodes=True;nt=scene.node_tree;nt.nodes.clear();r=nt.nodes.new('CompositorNodeRLayers');a=nt.nodes.new('CompositorNodeAlphaOver');a.inputs[1].default_value=(8,8,8,1);nt.links.new(r.outputs['Image'],a.inputs[2]);out=nt.nodes.new('CompositorNodeComposite');nt.links.new(a.outputs[0],out.inputs[0])
notes=bpy.data.texts.new('说明 · 原图对照第三版');notes.write('以本次原图为准重新塑造帽口、脸与身体比例。\n绒毛为原生 Curves，具有长短层次与向下的梳理方向。\n可按集合隐藏毛绒曲线提高编辑速度。\n参考图已打包；文件是外观设计。\n')
for screen in bpy.data.screens:
 for area in screen.areas:
  if area.type=='VIEW_3D':
   area.spaces.active.region_3d.view_perspective='CAMERA';area.spaces.active.overlay.show_overlays=False;area.spaces.active.shading.type='MATERIAL'
bpy.ops.object.select_all(action='DESELECT')
scene.render.filepath=str(OUT/'standing.png')
step=scene.copy();step.name='02 原图对照 · 小步抬脚'
sd=d.copy();sd.name='相机 · 绒毛侧面';side=bpy.data.objects.new(sd.name,sd);collections['09'].objects.link(side)
side.location=(.44,.94,.315);side.rotation_euler=(Vector((0,0,.160))-side.location).to_track_quat('-Z','Y').to_euler()
step.camera=side;step.frame_set(24);step.render.filepath=str(OUT/'small-step.png')
bpy.context.window.scene=scene;scene.frame_set(1)
blend=OUT/'shark_duck_reference_v3.blend';bpy.ops.wm.save_as_mainfile(filepath=str(blend))
scene.render.filepath=str(OUT/('standing.png' if MODE=='final' else 'preview.png'));bpy.ops.render.render(write_still=True)
if MODE=='final':
 bpy.context.window.scene=step;step.frame_set(24);step.render.filepath=str(OUT/'small-step.png');bpy.ops.render.render(write_still=True)
 bpy.context.window.scene=scene;scene.frame_set(1)
report={'createdAt':datetime.datetime.now(datetime.timezone.utc).isoformat(),'mode':MODE,'blender':bpy.app.version_string,'objects':len(bpy.data.objects),'hair_curve_objects':sum(o.type=='CURVES' for o in bpy.data.objects),'hair_strands':sum(len(o.data.curves) for o in bpy.data.objects if o.type=='CURVES'),'image':scene.render.filepath,'reference_packed':bool(im.packed_file)}
(OUT/'build-report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8');print('PLUSH_RENDER_COMPLETE',json.dumps(report,ensure_ascii=False))








