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
scene.name='01 参考图重做 · 长绒小黄鸭'

def tint(mat,c,rough=None):
 p=mat.node_tree.nodes.get('Principled BSDF');p.inputs['Base Color'].default_value=(*c,1);mat.diffuse_color=(*c,1)
 if rough is not None:p.inputs['Roughness'].default_value=rough
 return mat
for mat,c in [(bodymat,(.65,.43,.13)),(facemat,(.9,.73,.4)),(gray,(.15,.155,.16)),(trimat,(.21,.21,.215)),(peach,(.92,.44,.28)),(footmat,(.66,.29,.16)),(teethmat,(.92,.9,.82)),(gillmat,(.06,.064,.065))]:tint(mat,c)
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
bodyhair=hair_material('长绒 · 奶油金色纤维',(.80,.54,.16),(.99,.77,.32))
facehair=hair_material('脸绒 · 淡奶油纤维',(.77,.61,.32),(.98,.88,.58))
hathair=hair_material('帽绒 · 杂灰短纤维',(.08,.085,.09),(.24,.245,.25))
foothair=hair_material('脚绒 · 柔蜜桃',(.57,.24,.12),(.88,.48,.29))
whitehair=hair_material('软牙 · 象牙白纤维',(.8,.76,.65),(.99,.97,.88))

# Sample actual mesh surfaces, then comb each curve along the surface and downward.
def groom(obj,count,length,mat,seed=1,down=.85,width=.000055,variation=.35,lift=.50):
 bpy.context.view_layer.update();mesh=obj.data;mesh.calc_loop_triangles()
 v=np.array([v.co[:] for v in mesh.vertices],dtype=np.float64)
 vn=np.array([v.normal[:] for v in mesh.vertices],dtype=np.float64)
 tri=np.array([t.vertices[:] for t in mesh.loop_triangles],dtype=np.int32)
 a=v[tri[:,0]];b=v[tri[:,1]];c=v[tri[:,2]]
 area=np.linalg.norm(np.cross(b-a,c-a),axis=1);rng=np.random.default_rng(seed)
 ids=rng.choice(len(tri),count,p=area/area.sum());ix=tri[ids]
 uv=rng.random((count,2));su=np.sqrt(uv[:,0]);w=np.stack([1-su,su*(1-uv[:,1]),su*uv[:,1]],axis=1)
 roots=(v[ix]*w[:,:,None]).sum(axis=1);norm=(vn[ix]*w[:,:,None]).sum(axis=1)
 world=np.array(obj.matrix_world,dtype=np.float64);rot=world[:3,:3]
 roots=roots@rot.T+world[:3,3];norm=norm@np.linalg.inv(rot);norm/=np.maximum(np.linalg.norm(norm,axis=1,keepdims=True),1e-8)
 gravity=np.tile([0,0,-1.],(count,1));tang=gravity-norm*(gravity*norm).sum(axis=1,keepdims=True)
 tang/=np.maximum(np.linalg.norm(tang,axis=1,keepdims=True),1e-8)
 side=np.cross(norm,tang);side/=np.maximum(np.linalg.norm(side,axis=1,keepdims=True),1e-8)
 lengths=length*np.clip(rng.normal(1,variation,count),.28,1.75)
 # Fine undercoat and longer guard fibres coexist, with controlled flyaways.
 lengths*=np.where(rng.random(count)<.65,.63,1.12)
 if obj.name.startswith('身体'):lengths*=1-.5*np.clip((-norm[:,2]-.65)/.35,0,1)
 phase=rng.uniform(0,math.tau,count);sway=rng.normal(0,.25,count)
 coherent=.30*np.sin(roots[:,1]*260+roots[:,2]*180)+.16*np.sin(roots[:,1]*170-roots[:,2]*350)
 pts=[];K=7
 for t in np.linspace(0,1,K):
  outward=(.30*t+(lift-.30)*t*t)
  sweep=down*(.50*t+.50*t*t)
  wave=(.065*np.sin(t*math.tau*1.2+phase)-.065*np.sin(phase))*t+(sway+coherent)*t*t
  p=roots+norm*(lengths*outward)[:,None]+tang*(lengths*sweep)[:,None]+side*(lengths*wave)[:,None]
  p[:,2]=np.maximum(p[:,2],.003)
  pts.append(p)
 pos=np.stack(pts,axis=1).astype(np.float32)
 data=bpy.data.hair_curves.new(obj.name+' · 分层梳理长绒');data.add_curves([K]*count)
 data.attributes['position'].data.foreach_set('vector',pos.reshape(-1))
 radius=data.attributes.new('radius','FLOAT','POINT')
 rs=width*rng.uniform(.58,1.4,count)[:,None]*np.array([.80,1,.93,.8,.60,.34,.02])[None,:]
 radius.data.foreach_set('value',rs.astype(np.float32).reshape(-1))
 data.materials.append(mat)
 hairs_obj=bpy.data.objects.new(obj.name+' · 毛绒曲线',data)
 obj.users_collection[0].objects.link(hairs_obj)
 hairs_obj['毛感']='长短分层、顺重力梳理、真实弯曲纤维；原生 Curves 可编辑。'
 hairs_obj['毛发根数']=count;hairs_obj['基础毛长_mm']=length*1000
 return hairs_obj

def recalc(obj):
 bm=bmesh.new();bm.from_mesh(obj.data);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(obj.data);bm.free();return obj

def mesh_curve(obj):
 bpy.context.view_layer.objects.active=obj;bpy.ops.object.select_all(action='DESELECT');obj.select_set(True)
 bpy.ops.object.convert(target='MESH');return bpy.context.object

BODY=Vector((-.007,0,.097));BR=Vector((.078,.098,.071))
HEAD=Vector((.015,0,.207));HR=Vector((.061,.068,.057))
HC=Vector((-.012,0,.221));R=Vector((.090,.086,.079))
body=sphere('身体 · 矮圆棉花肚',BODY,BR,bodymat,'01',96,64)
groom(body,250000,.016,bodyhair,17,.78,.00006,.40,.76)
head=sphere('脸 · 小圆脸颊',HEAD,HR,facemat,'02',96,64)
groom(head,100000,.0052,facehair,23,.72,.000044,.35,.65)
for sign,label in [(1,'左'),(-1,'右')]:
 y=sign*.035;z=.216
 x=HEAD.x+HR.x*math.sqrt(1-(y/HR.y)**2-((z-HEAD.z)/HR.z)**2)
 sphere(label+'眼 · 细棕边',(x+.001,y,z),(.004,.0097,.0102),rimmat,'02')
 sphere(label+'眼 · 黑亮圆眼',(x+.0045,y,z),(.0055,.0092,.0097),eyemat,'02')
# Small beak with a rounded peach upper piece and a yellow lower tip.
verts=[];faces=[];N=48
rings=[(.069,.009,.011,.209),(.079,.0125,.0125,.208),(.090,.007,.010,.202),(.098,.0028,.0035,.195),(.099,.00035,.0004,.193)]
for x,ry,rz,zc in rings:
 for j in range(N):
  a=j*math.tau/N;verts.append((x,ry*math.sin(a),zc+rz*math.cos(a)))
for i in range(len(rings)-1):
 for j in range(N):
  a=i*N+j;b=i*N+(j+1)%N;faces.append((a,b,b+N,a+N))
faces.extend([tuple(range(N-1,-1,-1)),tuple((len(rings)-1)*N+j for j in range(N))])
beak=recalc(meshobj('小嘴 · 蜜桃上喙',verts,faces,peach,'02'));beak.modifiers.new('软喙圆润','SUBSURF').levels=2
lower=material('下喙 · 杏黄',(.9,.58,.16),.6)
sphere('小嘴 · 下喙',(.084,0,.193),(.009,.008,.0045),lower,'02')

for sign,label,key in [(1,'左','03'),(-1,'右','04')]:
 o=sphere(label+'翅膀 · 蓬松肩',(.018,sign*.090,.136),(.032,.019,.034),facemat,key)
 o.rotation_euler[0]=sign*.30
 groom(o,27000,.010,bodyhair,40+sign,.94,.000057,.35,.5)
 for j in range(3):
  x=-.006+j*.018;z=.111-abs(j-1)*.003
  tip=sphere(label+'翅膀 · 灰色羽尖 '+str(j),(x,sign*.107,z),(.011,.008,.016),gray,key,48,32)
  tip.rotation_euler[0]=sign*.25;groom(tip,3200,.003,hathair,60+j+sign,.8,.000039)
  yellow=sphere(label+'翅膀 · 奶黄羽片 '+str(j),(x+.001,sign*.105,z+.015),(.012,.010,.020),facemat,key,48,32)
  yellow.rotation_euler[0]=sign*.25;groom(yellow,5000,.006,bodyhair,70+j+sign,.96,.00005)
for sign,label,key in [(1,'左','05'),(-1,'右','06')]:
 y=sign*.048
 sphere(label+'脚 · 薄软底',(.012,y,.005),(.026,.023,.003),solemat,key)
 o=sphere(label+'脚 · 脚背',(.011,y,.016),(.030,.025,.013),footmat,key)
 groom(o,7000,.0014,foothair,90+sign,.7,.000037)
 for j in range(3):
  toe=sphere(label+'脚 · 圆脚趾 '+str(j),(.035,y+(j-1)*.017,.013),(.018,.010,.010),footmat,key,48,32)
  groom(toe,3000,.0011,foothair,100+j+sign,.65,.00003)

# The brow is forward and low; the opening broadens towards the cheeks.
def opening(p):return .89-.21*math.cos(p)+.09*math.sin(p)**2

def shell_point(t,p):
 # Subtle sewn-panel waviness gives the cloth a soft silhouette.
 ripple=1+.010*math.sin(5*p+.4)*math.sin(t)**4+.006*math.cos(9*p-2*t)
 chin=.025*max(0,-math.cos(p))**1.3*math.exp(-7*max(0,t-opening(p)))
 return HC+Vector((R.x*math.cos(t)+chin,R.y*math.sin(t)*math.sin(p)*ripple,R.z*math.sin(t)*math.cos(p)*ripple))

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
groom(hood,85000,.0037,hathair,123,.64,.000039,.4,.72)
solid=hood.modifiers.new('柔软帽布厚度','SOLIDIFY');solid.thickness=.002;solid.offset=-1
rim=mesh_curve(path('鲨鱼帽 · 毛绒软包边',[lip_point(j*math.tau/160) for j in range(160)],.0027,trimat,'07',True))
groom(rim,18000,.0025,hathair,125,.55,.000037,.40,.7)
# Closely spaced, flat felt triangles sewn into the hood opening.
angles=[-1.15+i*.2555 for i in range(10)]+[1.77+i*.305 for i in range(10)]
for idx,p in enumerate(angles):
 base=lip_point(p)+Vector((.0013,0,0));inward=Vector((0,-math.sin(p),-math.cos(p))).normalized()
 tangent=(lip_point(p+.01)-lip_point(p-.01)).normalized()
 length=.0093 if math.cos(p)>0 else .0074
 vs=[];fs=[];sides=12
 for t,width,depth in [(0,.0071,.0006),(.13,.0065,.001),(.72,.0024,.00085),(1,.00035,.0003)]:
  c=base+inward*length*t+Vector((.001*math.sin(t*math.pi),0,0))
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
 n=Vector((.44,sign*.79,.44)).normalized();p=HC+Vector((R.x*n.x,R.y*n.y,R.z*n.z))
 normal=Vector((n.x/R.x,n.y/R.y,n.z/R.z)).normalized()
 for name,offset,r,depth,mat in [('细眼圈',.0015,.0103,.0018,whitemat),('黑眼',.003,.0094,.0029,eyemat)]:
  eye=sphere('鲨鱼帽 · '+label+name,p+normal*offset,(r,r,depth),mat,'07');eye.rotation_euler=normal.to_track_quat('Z','Y').to_euler()
 for j in range(3):
  pts=[]
  for k in range(12):
   t=k/11;x=.024-.017*t;z=.225-j*.010-.0032*math.sin(t*math.pi)
   y=sign*(R.y*math.sqrt(max(.05,1-((x-HC.x)/R.x)**2-((z-HC.z)/R.z)**2))+.0021)
   pts.append((x,y,z))
  path('鲨鱼帽 · '+label+'刺绣鳃 '+str(j),pts,.0011,gillmat,'07')

def cloth_fin(name,outline,xcenter,thickness,seed):
 vs=[(xcenter+s*thickness/2,y,z) for s in (-1,1) for y,z in outline];n=len(outline)
 fs=[tuple(range(n-1,-1,-1)),tuple(range(n,2*n))]+[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
 o=recalc(meshobj(name,vs,fs,gray,'07'))
 mod=o.modifiers.new('柔软布鳍圆角','BEVEL');mod.width=.004;mod.segments=5
 bpy.context.view_layer.objects.active=o;bpy.ops.object.modifier_apply(modifier=mod.name)
 groom(o,9500,.0032,hathair,seed,.5,.00004,.38,.7)
 return o
cloth_fin('鲨鱼帽 · 歪歪的软背鳍',[(-.018,.293),(-.005,.314),(.018,.334),(.030,.334),(.036,.323),(.031,.303),(.039,.289)],-.044,.016,250)
for sign,label in [(1,'左'),(-1,'右')]:
 cloth_fin('鲨鱼帽 · '+label+'软侧鳍',[(sign*.076,.217),(sign*.094,.209),(sign*.120,.188),(sign*.124,.180),(sign*.114,.181),(sign*.079,.190),(sign*.073,.199)],-.023,.018,260+sign)

# Keep all editable shapes and groom objects together in named groups.
for key in ['01','02','03','04','05','06','07']:
 objects=list(collections[key].objects);pivot=bpy.data.objects.new(collections[key].name+' / 整组控制',None);collections[key].objects.link(pivot)
 pivot.empty_display_size=.015
 if key in ['05','06']:pivot.location=(.006,.048 if key=='05' else -.048,.022)
 bpy.context.view_layer.update()
 for obj in objects:
  world=obj.matrix_world.copy();obj.parent=pivot;obj.matrix_world=world
 if key=='05':
  rest=pivot.location.copy()
  for f,dx,dz,angle in [(1,0,0,0),(24,.016,.021,-12),(48,0,0,0)]:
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
cam.location=(.9,.22,.315);cam.rotation_euler=(Vector((0,0,.162))-cam.location).to_track_quat('-Z','Y').to_euler()
d.type='ORTHO';d.ortho_scale=.377;d.clip_start=.001;scene.camera=cam
prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
for dev in prefs.devices:dev.use=dev.type=='OPTIX'
scene.render.engine='CYCLES';scene.cycles.device='GPU';scene.cycles.samples=192 if MODE=='final' else 48
scene.cycles.use_denoising=True;scene.cycles.adaptive_threshold=.02
scene.cycles.max_bounces=8;scene.cycles.diffuse_bounces=4;scene.cycles.glossy_bounces=4
scene.render.resolution_x=1800 if MODE=='final' else 1000;scene.render.resolution_y=scene.render.resolution_x;scene.render.resolution_percentage=100
scene.render.image_settings.file_format='PNG';scene.render.image_settings.color_mode='RGBA';scene.render.film_transparent=True
scene.view_settings.view_transform='AgX';scene.view_settings.look='AgX - Medium High Contrast';scene.view_settings.exposure=0
scene.use_nodes=True;nt=scene.node_tree;nt.nodes.clear();r=nt.nodes.new('CompositorNodeRLayers');a=nt.nodes.new('CompositorNodeAlphaOver');a.inputs[1].default_value=(8,8,8,1);nt.links.new(r.outputs['Image'],a.inputs[2]);out=nt.nodes.new('CompositorNodeComposite');nt.links.new(a.outputs[0],out.inputs[0])
notes=bpy.data.texts.new('说明 · 第二版毛绒');notes.write('以本次原图为准重新塑造帽口、脸与身体比例。\n绒毛为原生 Curves，具有长短层次与向下的梳理方向。\n可按集合隐藏毛绒曲线提高编辑速度。\n参考图已打包；文件是外观设计。\n')
for screen in bpy.data.screens:
 for area in screen.areas:
  if area.type=='VIEW_3D':
   area.spaces.active.region_3d.view_perspective='CAMERA';area.spaces.active.overlay.show_overlays=False;area.spaces.active.shading.type='MATERIAL'
bpy.ops.object.select_all(action='DESELECT')
step=scene.copy();step.name='02 参考图重做 · 小步抬脚'
sd=d.copy();sd.name='相机 · 绒毛侧面';side=bpy.data.objects.new(sd.name,sd);collections['09'].objects.link(side)
side.location=(.60,.90,.315);side.rotation_euler=(Vector((0,0,.160))-side.location).to_track_quat('-Z','Y').to_euler()
step.camera=side;step.frame_set(24)
bpy.context.window.scene=scene;scene.frame_set(1)
blend=OUT/'shark_duck_plush_v2.blend';bpy.ops.wm.save_as_mainfile(filepath=str(blend))
scene.render.filepath=str(OUT/('standing.png' if MODE=='final' else 'preview.png'));bpy.ops.render.render(write_still=True)
if MODE=='final':
 bpy.context.window.scene=step;step.frame_set(24);step.render.filepath=str(OUT/'small-step.png');bpy.ops.render.render(write_still=True)
 bpy.context.window.scene=scene;scene.frame_set(1)
report={'createdAt':datetime.datetime.now(datetime.timezone.utc).isoformat(),'mode':MODE,'blender':bpy.app.version_string,'objects':len(bpy.data.objects),'hair_curve_objects':sum(o.type=='CURVES' for o in bpy.data.objects),'hair_strands':sum(len(o.data.curves) for o in bpy.data.objects if o.type=='CURVES'),'image':scene.render.filepath,'reference_packed':bool(im.packed_file)}
(OUT/'build-report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8');print('PLUSH_RENDER_COMPLETE',json.dumps(report,ensure_ascii=False))



