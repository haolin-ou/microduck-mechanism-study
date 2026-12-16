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

# Reference-driven revision; all distances are metres, front points along +X.
from mathutils import Matrix
import sys, datetime
MODE = sys.argv[sys.argv.index('--')+1] if '--' in sys.argv else 'preview'
scene.name='01 站立 · 鲨鱼帽小黄鸭'
HEAD=Vector((.009,0,.231)); HR=Vector((.072,.078,.070))
BODY=Vector((-.009,0,.113)); BR=Vector((.087,.110,.088))
HC=Vector((-.006,0,.235)); R=Vector((.094,.095,.085)); opening=.985

def color(mat,rgb,rough=None):
 mat.diffuse_color=(*rgb,1)
 p=mat.node_tree.nodes.get('Principled BSDF');p.inputs['Base Color'].default_value=(*rgb,1)
 if rough is not None:p.inputs['Roughness'].default_value=rough
 return mat
color(bodymat,(.80,.53,.17));color(facemat,(.98,.77,.37))
color(gray,(.125,.14,.155));color(trimat,(.36,.375,.38))
color(footmat,(.92,.45,.29));color(peach,(.97,.48,.28))
color(floormat,(.91,.90,.87));color(teethmat,(.97,.95,.88))
color(rimmat,(.55,.34,.16));color(gillmat,(.085,.095,.11))

# Real Cycles hair fibres: denser roots and interpolated children, not a painted texture.
def fur(obj,length,count=5000,children=16,seed=1):
 bpy.context.view_layer.objects.active=obj
 bpy.ops.object.select_all(action='DESELECT');obj.select_set(True)
 bpy.ops.object.particle_system_add()
 system=obj.particle_systems[-1];system.seed=seed
 p=system.settings;p.name=obj.name+' · 可编辑绒毛'
 p.type='HAIR';p.count=count;p.hair_length=length;p.hair_step=3
 p.child_type='INTERPOLATED';p.child_percent=4;p.rendered_child_count=children
 p.root_radius=.50;p.tip_radius=.035;p.radius_scale=.00013
 p.roughness_1=.0007;p.roughness_1_size=.8;p.roughness_2=.00025
 p.roughness_endpoint=.00065;p.clump_factor=.16;p.clump_shape=.3
 p.child_length=.90;p.child_length_threshold=.20
 p.material=1
 obj['绒毛说明']='真实 Blender 毛发粒子；可调长度、密度与子粒子。'
 return obj

body=fur(sphere('身体 · 蓬松圆肚子',BODY,BR,bodymat,'01'),.0062,10500,20,17)
head=fur(sphere('脸 · 奶油黄圆脸',HEAD,HR,facemat,'02'),.0033,6500,18,23)
for sign,label in [(1,'左'),(-1,'右')]:
 y=sign*.033;z=.247
 x=HEAD.x+HR.x*math.sqrt(1-(y/HR.y)**2-((z-HEAD.z)/HR.z)**2)
 sphere(label+'眼 · 细眼眶',(x+.0005,y,z),(.003,.0099,.0120),rimmat,'02')
 sphere(label+'眼 · 黑玻璃',(x+.0028,y,z),(.0052,.0089,.0108),eyemat,'02')
# Soft peach beak, narrower and shorter than the earlier blockout.
verts=[];faces=[];N=48
rings=[(.076,.011,.012,.229),(.084,.0128,.015,.228),(.095,.009,.012,.222),(.104,.003,.004,.215),(.105,.0004,.0005,.214)]
for x,ry,rz,zc in rings:
 for j in range(N):
  a=j*math.tau/N;verts.append((x,ry*math.sin(a),zc+rz*math.cos(a)))
for i in range(len(rings)-1):
 for j in range(N):
  a=i*N+j;b=i*N+(j+1)%N;faces.append((a,b,b+N,a+N))
faces.extend([tuple(range(N-1,-1,-1)),tuple((len(rings)-1)*N+j for j in range(N))])
beak=meshobj('嘴 · 桃色上喙',verts,faces,peach,'02');beak.modifiers.new('软喙表面','SUBSURF').levels=2
lower=material('下喙 · 奶杏色',(.98,.64,.27),.52)
sphere('嘴 · 下喙',(.088,0,.214),(.010,.009,.004),lower,'02')

# Rounded wings with distinct soft feather tips.
for sign,label,group in [(1,'左','03'),(-1,'右','04')]:
 center=(.018,sign*.102,.154)
 wing=fur(sphere(label+'翅膀 · 奶黄绒面',center,(.034,.017,.047),facemat,group),.004,3000,15,31+sign)
 wing.rotation_euler[0]=sign*math.radians(20)
 for j in range(3):
  x=-.009+j*.020;z=.111-abs(j-1)*.004
  tip=fur(sphere(label+'翅膀 · 灰羽尖 '+str(j+1),(x,sign*.117,z),(.013,.009,.022),gray,group,48,28),.0015,450,12,42+j)
  tip.rotation_euler[0]=sign*.21
  feather=fur(sphere(label+'翅膀 · 黄羽 '+str(j+1),(x+.001,sign*.119,z+.020),(.014,.010,.024),facemat,group,48,28),.003,750,12,51+j)
  feather.rotation_euler[0]=sign*.21

# Small peach feet, with dark soles hidden in standing and revealed in the step pose.
for sign,label,group in [(1,'左','05'),(-1,'右','06')]:
 y=sign*.051
 sphere(label+'脚 · 薄软脚底',(.011,y,.006),(.035,.030,.005),solemat,group)
 fur(sphere(label+'脚 · 绒脚背',(.010,y,.020),(.033,.027,.016),footmat,group),.0009,1900,8,60+sign)
 for j in range(3):
  c=(.037,y+(j-1)*.018,.015)
  fur(sphere(label+'脚趾 '+str(j+1),c,(.019,.0105,.0115),footmat,group,48,28),.00075,550,8,73+j+sign)

# Hollow fabric shark hood with a genuine face opening.
verts=[];faces=[];rows=48;cols=128
for i in range(rows):
 t=opening+(math.pi-.002-opening)*i/(rows-1)
 for j in range(cols):
  p=j*math.tau/cols
  verts.append(tuple(HC+Vector((R.x*math.cos(t),R.y*math.sin(t)*math.sin(p),R.z*math.sin(t)*math.cos(p)))))
for i in range(rows-1):
 for j in range(cols):
  a=i*cols+j;b=i*cols+(j+1)%cols;faces.append((a,b,b+cols,a+cols))
hood=meshobj('鲨鱼帽 · 开口布帽',verts,faces,gray,'07')
solid=hood.modifiers.new('厚绒布','SOLIDIFY');solid.thickness=.002;solid.offset=-1
bpy.context.view_layer.objects.active=hood;bpy.ops.object.modifier_apply(modifier=solid.name)
fur(hood,.0023,12500,20,81)
def lip_point(p):
 return HC+Vector((R.x*math.cos(opening),R.y*math.sin(opening)*math.sin(p),R.z*math.sin(opening)*math.cos(p)))
path('鲨鱼帽 · 灰绒包边',[lip_point(j*math.tau/128) for j in range(128)],.0030,trimat,'07',True)
# Pillow-shaped felt triangles around top and lower opening.
for idx,p in enumerate([-.99+i*.2475 for i in range(9)]+[2.03+i*.265 for i in range(9)]+[-1.48,1.48]):
 base=lip_point(p)+Vector((.0022,0,0))
 inward=Vector((0,-math.sin(p),-math.cos(p))).normalized()
 tangent=Vector((0,math.cos(p),-math.sin(p))).normalized()
 length=.0103 if math.cos(p)>0 else .0085
 vs=[];fs=[];sides=12
 for t,width,thickness in [(0,.0048,.0014),(.12,.0051,.0021),(.75,.0020,.0016),(1,.00045,.0005)]:
  c=base+inward*(length*t)+Vector((.0007*math.sin(t*math.pi),0,0))
  for j in range(sides):
   a=j*math.tau/sides;vs.append(tuple(c+tangent*(width*math.cos(a))+Vector((thickness*math.sin(a),0,0))))
 for k in range(3):
  for j in range(sides):
   a=k*sides+j;b=k*sides+(j+1)%sides;fs.append((a,b,b+sides,a+sides))
 fs.extend([tuple(range(sides-1,-1,-1)),tuple(3*sides+j for j in range(sides))])
 tooth=meshobj('鲨鱼帽 · 软布牙 %02d'%(idx+1),vs,fs,teethmat,'07')
 tooth.modifiers.new('牙尖柔化','SUBSURF').levels=2

# Inlaid shark eyes and curved embroidered gills, fitted to the cap surface.
for sign,label in [(1,'左'),(-1,'右')]:
 n=Vector((.43,sign*.82,.38)).normalized()
 p=HC+Vector((R.x*n.x,R.y*n.y,R.z*n.z))
 normal=Vector((n.x/R.x,n.y/R.y,n.z/R.z)).normalized()
 for name,offset,radius,depth,mat in [('细白眼圈',.001,.0122,.0024,whitemat),('黑眼',.0031,.0109,.0030,eyemat)]:
  eye=sphere('鲨鱼帽 · '+label+name,p+normal*offset,(radius,radius,depth),mat,'07')
  eye.rotation_euler=normal.to_track_quat('Z','Y').to_euler()
 for j in range(3):
  z=.240-j*.011
  pts=[]
  for k in range(9):
   t=k/8;x=.030-.022*t
   zz=z-.003*math.sin(t*math.pi)
   yy=sign*(R.y*math.sqrt(max(.05,1-((x-HC.x)/R.x)**2-((zz-HC.z)/R.z)**2))+.0011)
   pts.append((x,yy,zz))
  path('鲨鱼帽 · '+label+'鳃线 '+str(j+1),pts,.00135,gillmat,'07')

def padded_fin(name,outline,thickness,axis,mat,seed):
 # A softly bevelled, closed cloth fin, keeping the characteristic triangular silhouette.
 vs=[]
 for sign in (-1,1):
  for a,b in outline:
   vs.append((a,sign*thickness/2,b) if axis=='Y' else (sign*thickness/2-.015,a,b))
 n=len(outline);fs=[tuple(range(n-1,-1,-1)),tuple(range(n,2*n))]
 fs.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
 o=meshobj(name,vs,fs,mat,'07')
 bm=bmesh.new();bm.from_mesh(o.data);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(o.data);bm.free()
 b=o.modifiers.new('布鳍圆润边缘','BEVEL');b.width=.0045;b.segments=4
 # Apply bevel before growing fuzz so emitters cover the rounded surface.
 bpy.context.view_layer.objects.active=o;bpy.ops.object.modifier_apply(modifier=b.name)
 fur(o,.0017,1800,10,seed)
 return o
padded_fin('鲨鱼帽 · 顶背鳍',[(-.065,.299),(-.058,.325),(-.035,.349),(-.024,.351),(-.017,.344),(-.022,.326),(-.009,.306)],.016,'Y',gray,91)
for sign,label in [(1,'左'),(-1,'右')]:
 outline=[(sign*.079,.228),(sign*.092,.224),(sign*.124,.205),(sign*.136,.190),(sign*.127,.188),(sign*.088,.194),(sign*.075,.199)]
 padded_fin('鲨鱼帽 · '+label+'侧鳍',outline,.019,'X',gray,92+sign)
# Discreet top seam.
pts=[]
for t in [1.06+i*.035 for i in range(50)]:
 pts.append(tuple(HC+Vector((R.x*math.cos(t),0,R.z*math.sin(t)))+Vector((0,0,.0009))))
path('鲨鱼帽 · 帽顶缝线',pts,.00038,trimat,'07')

# Separate editable controls; shared geometry with stored stand/step poses.
pivots={}
for key in ['01','02','03','04','05','06','07']:
 objects=list(collections[key].objects)
 pivot=bpy.data.objects.new(collections[key].name+' / 整组控制',None);collections[key].objects.link(pivot)
 pivot.empty_display_type='PLAIN_AXES';pivot.empty_display_size=.018
 pivot.location=(.006,(-.051 if key=='06' else .051),.032) if key in ['05','06'] else (0,0,0)
 bpy.context.view_layer.update()
 for o in objects:
  world=o.matrix_world.copy();o.parent=pivot;o.matrix_world=world
 pivots[key]=pivot
foot=pivots['05'];rest=foot.location.copy()
for frame,dx,dz,angle in [(1,0,0,0),(24,.021,.027,-15),(48,0,0,0)]:
 foot.location=rest+Vector((dx,0,dz));foot.rotation_euler[1]=math.radians(angle)
 foot.keyframe_insert('location',frame=frame);foot.keyframe_insert('rotation_euler',frame=frame)
scene.frame_start=1;scene.frame_end=48;scene.frame_set(1)
scene.timeline_markers.new('站立外观',frame=1);scene.timeline_markers.new('小步抬脚 · 外观姿势',frame=24)
scene['来源']='Local Blender revision of the existing editable chick; no Lux3D cloud generation.'
scene['说明']='参考图外观与抬脚摆姿；不是机械结构或布料运动验证。'
ref=HERE/'reference.png'
if ref.exists():
 im=bpy.data.images.load(str(ref));im.name='当前参考图 · 鲨鱼帽小黄鸭';im.use_fake_user=True;im.pack()
scene.unit_settings.system='METRIC';scene.unit_settings.length_unit='MILLIMETERS'
# Warm white seamless product-photography setup.
bpy.ops.mesh.primitive_plane_add(size=200);floor=put(bpy.context.object,'暖白无缝背景',floormat,'09');floor.is_shadow_catcher=True
scene.world=bpy.data.worlds.new('柔白摄影棚');scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs[0].default_value=(.86,.91,1,1)
scene.world.node_tree.nodes['Background'].inputs[1].default_value=.4
for name,loc,power,size in [('主柔光',(.38,-.45,.62),12,.50),('正面补光',(.55,.38,.37),8,.44),('帽顶轮廓光',(-.37,.08,.60),13,.40)]:
 d=bpy.data.lights.new(name,'AREA');d.energy=power;d.shape='DISK';d.size=size
 o=bpy.data.objects.new(name,d);collections['09'].objects.link(o);o.location=loc
 o.rotation_euler=(Vector((0,0,.17))-o.location).to_track_quat('-Z','Y').to_euler()
def camera(name,loc,target,scale):
 d=bpy.data.cameras.new(name);o=bpy.data.objects.new(name,d);collections['09'].objects.link(o)
 o.location=loc;o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler()
 d.type='ORTHO';d.ortho_scale=scale;d.clip_start=.001;return o
front=camera('相机 · 站立正面',(.90,.12,.335),(0,0,.171),.412)
stepcam=camera('相机 · 抬脚侧面',(.60,.91,.347),(.006,0,.171),.410)
scene.camera=front
step=bpy.data.scenes.new('02 小步抬脚 · 侧面')
for col in collections.values():step.collection.children.link(col)
step.camera=stepcam;step.world=scene.world;step.frame_start=1;step.frame_end=48;step.frame_set(24)
step.unit_settings.system='METRIC';step.unit_settings.length_unit='MILLIMETERS'
prefs=bpy.context.preferences.addons['cycles'].preferences
try:
 prefs.compute_device_type='OPTIX';prefs.get_devices()
 for d in prefs.devices:d.use=d.type=='OPTIX'
 device='GPU'
except Exception:device='CPU'
for sc in [scene,step]:
 sc.render.engine='CYCLES';sc.cycles.device=device;sc.cycles.samples=128
 sc.cycles.use_denoising=True;sc.cycles.adaptive_threshold=.035
 sc.cycles.max_bounces=6;sc.cycles.diffuse_bounces=3;sc.cycles.glossy_bounces=3
 sc.render.resolution_x=1600;sc.render.resolution_y=1600;sc.render.resolution_percentage=100
 sc.render.image_settings.file_format='PNG';sc.render.image_settings.color_mode='RGBA'
 sc.render.film_transparent=True;sc.view_settings.view_transform='AgX'
 sc.view_settings.look='AgX - Medium High Contrast';sc.view_settings.exposure=-.3
 sc.render.fps=24
 sc.use_nodes=True;tree=sc.node_tree;tree.nodes.clear()
 layers=tree.nodes.new('CompositorNodeRLayers');layers.scene=sc
 over=tree.nodes.new('CompositorNodeAlphaOver');over.inputs[0].default_value=1
 over.inputs[1].default_value=(8,8,8,1)
 tree.links.new(layers.outputs['Image'],over.inputs[2])
 composite=tree.nodes.new('CompositorNodeComposite');tree.links.new(over.outputs[0],composite.inputs[0])
notes=bpy.data.texts.new('使用说明 · 鲨鱼帽小黄鸭')
notes.write('按参考图修改后的外观模型。\n场景 01：正面站立，帧 1。场景 02：小步抬脚，帧 24。\n身体、脸、翅膀、脚、鲨鱼帽均可分别编辑。\n绒毛使用 Blender 原生毛发粒子。Cycles / OptiX 渲染。\n参考图片已打包。\n抬脚为外观姿势示意，未声称内部机构、服装碰撞或真实步态验证。\n')
bpy.context.window.scene=scene;scene.frame_set(1)
for screen in bpy.data.screens:
 for area in screen.areas:
  if area.type=='VIEW_3D':
   area.spaces.active.region_3d.view_perspective='CAMERA';area.spaces.active.overlay.show_overlays=False
   area.spaces.active.shading.type='MATERIAL';area.spaces.active.clip_start=.001
bpy.ops.object.select_all(action='DESELECT')
file=OUT/'shark_duck.blend';bpy.ops.wm.save_as_mainfile(filepath=str(file))
report={'createdAt':datetime.datetime.now(datetime.timezone.utc).isoformat(),'blender':bpy.app.version_string,'render_engine':'Cycles','device':device,'mode':MODE,'scenes':[s.name for s in bpy.data.scenes],'objects':len(bpy.data.objects),'particle_systems':sum(len(o.particle_systems) for o in bpy.data.objects),'source_reference_packed':bool(ref.exists()),'internal_mechanics_validated':False}
(OUT/'build-report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
for sc,frame,name in [(scene,1,'standing'),(step,24,'small-step')]:
 bpy.context.window.scene=sc;sc.frame_set(frame)
 if MODE=='preview':sc.render.resolution_percentage=50;sc.cycles.samples=32
 sc.render.filepath=str(OUT/(name+('-preview' if MODE=='preview' else '')+'.png'))
 bpy.ops.render.render(write_still=True)
bpy.context.window.scene=scene;scene.frame_set(1)
print('SHARK_DUCK_BUILD_AND_RENDER_COMPLETE',json.dumps(report,ensure_ascii=False))




