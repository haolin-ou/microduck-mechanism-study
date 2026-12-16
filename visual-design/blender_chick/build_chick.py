"""Editable chick exterior, modelled locally in Blender. No simulation claims."""
import bpy, math, random, json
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

HEAD=Vector((.007,0,.225));HR=Vector((.078,.087,.078))
BODY=Vector((-.012,0,.119));BR=Vector((.080,.084,.087))
sphere('身体 · 圆肚子',BODY,BR,bodymat,'01')
hairs('身体 · 细绒',BODY,BR,12500,.0025,furmat,'01',17,lambda p,n:p.z>-.078)
# The soft breast patch follows the rounded silhouette without a hard armor seam.
# Continuous plush belly; avoid a separate plate-like breast patch.

sphere('头部 · 大圆脸',HEAD,HR,facemat,'02')
hairs('头部 · 柔软绒毛',HEAD,HR,13500,.0021,facefur,'02',23)
for sign,label in [(1,'左'),(-1,'右')]:
 y=sign*.034;z=.237
 x=HEAD.x+HR.x*math.sqrt(1-(y/HR.y)**2-((z-HEAD.z)/HR.z)**2)
 sphere(label+'眼 · 软眼眶',(x+.002,y,z),(.0045,.0142,.0180),rimmat,'02')
 sphere(label+'眼 · 玻璃',(x+.006,y,z),(.008,.0123,.0155),eyemat,'02')
 # Small highlights are physical bright objects, not image decals.
 sphere(label+'眼 · 高光',(x+.013,y-.0038,z+.005),(.0013,.0024,.0030),whitemat,'02',32,20)
 cy=sign*.052;cz=.211;cx=HEAD.x+HR.x*math.sqrt(1-(cy/HR.y)**2-((cz-HEAD.z)/HR.z)**2)
 sphere(label+'脸颊',(cx+.0007,cy,cz),(.0025,.010,.007),blush,'02')
# Rounded tapered chick beak, not a flat duck bill.
verts=[];faces=[];N=48
rings=[(.077,.016,.016,.210),(.087,.017,.019,.208),(.098,.012,.015,.204),(.109,.004,.006,.198),(.111,.0003,.0005,.195)]
for x,ry,rz,zc in rings:
 for j in range(N):
  a=j*math.tau/N;verts.append((x,ry*math.sin(a),zc+rz*math.cos(a)))
for i in range(len(rings)-1):
 for j in range(N):a=i*N+j;b=i*N+(j+1)%N;faces.append((a,b,b+N,a+N))
faces.append(tuple(range(N-1,-1,-1)));faces.append(tuple((len(rings)-1)*N+j for j in range(N)))
beak=meshobj('嘴 · 上喙',verts,faces,peach,'02');sub=beak.modifiers.new('柔化轮廓','SUBSURF');sub.levels=2
sphere('嘴 · 下喙',(.090,0,.190),(.014,.012,.0055),footmat,'02')
for i,(x,z) in enumerate([(-.008,.304),(.007,.309),(.020,.304)]):
 o=sphere('冠毛 '+str(i+1),(x,0,z),(.008,.007,.017),bodymat,'08');o.rotation_euler[1]=-.22+i*.12
for sign,label,group in [(1,'左','03'),(-1,'右','04')]:
 center=(.006,sign*.082,.133);r=(.031,.012,.054);rot=sign*math.radians(19)
 o=sphere(label+'翅膀',center,r,facemat,group);o.rotation_euler[0]=rot
 hairs(label+'翅膀 · 细绒',center,r,3600,.0020,facefur,group,31+sign,rotate_x=rot)
 # Subtle feather separations on the wing's outer face.
 for j in (-1,0,1):
  path(label+'翅 · 绒缝 '+str(j),[(.012+j*.008,sign*.096,.119),(.017+j*.008,sign*.102,.099),(.012+j*.007,sign*.101,.084)],.00038,bodymat,group)
for sign,label,group in [(1,'左','05'),(-1,'右','06')]:
 y=sign*.046
 sphere(label+'脚 · 黑色脚底',(.012,y,.007),(.040,.034,.007),solemat,group)
 sphere(label+'脚 · 绒脚背',(.009,y,.024),(.037,.032,.018),footmat,group)
 hairs(label+'脚 · 脚背短绒',(.009,y,.024),(.037,.032,.018),2200,.0012,footfur,group,60+sign,lambda p,n:n.z>-.15)
 for j in range(3):
  c=(.037,y+(j-1)*.019,.020)
  sphere(label+'脚趾 '+str(j+1),c,(.020,.012,.013),footmat,group,48,28)
  hairs(label+'脚趾绒 '+str(j+1),c,(.020,.012,.013),500,.0010,footfur,group,70+j+sign*4,lambda p,n:n.z>-.1)
 # Separate ankle cuffs are editable with each foot, mostly hidden by belly.
 pts=[(.002+.026*math.cos(t),y+.025*math.sin(t),.038) for t in [j*math.tau/48 for j in range(48)]]
 path(label+'脚 · 脚口包边',pts,.0028,facemat,group,True)

# Optional shark hood: open cap with thickness, not a solid ball over the face.
HC=HEAD+Vector((-.002,0,.004));R=HR+Vector((.009,.008,.008));opening=.95
verts=[];faces=[];rows=42;cols=96
for i in range(rows):
 t=opening+(math.pi-.001-opening)*i/(rows-1)
 for j in range(cols):
  p=j*math.tau/cols;verts.append(tuple(HC+Vector((R.x*math.cos(t),R.y*math.sin(t)*math.sin(p),R.z*math.sin(t)*math.cos(p)))))
for i in range(rows-1):
 for j in range(cols):a=i*cols+j;b=i*cols+(j+1)%cols;faces.append((a,b,b+cols,a+cols))
hood=meshobj('帽子 · 开口绒布帽壳',verts,faces,gray,'07')
solid=hood.modifiers.new('帽布厚度','SOLIDIFY');solid.thickness=.002;solid.offset=-1
bev=hood.modifiers.new('帽沿柔化','BEVEL');bev.width=.001;bev.segments=3
hairs('帽子 · 灰色短绒',HC,R,14000,.00165,grayfur,'07',81,lambda p,n:n.x<math.cos(opening))
lip=[]
for j in range(96):
 p=j*math.tau/96;lip.append(HC+Vector((R.x*math.cos(opening),R.y*math.sin(opening)*math.sin(p),R.z*math.sin(opening)*math.cos(p))))
path('帽子 · 加厚包边',lip,.0036,trimat,'07',True)
for i,p in enumerate([-.98,-.67,-.34,0,.34,.67,.98]):
 base=HC+Vector((R.x*math.cos(opening),R.y*math.sin(opening)*math.sin(p),R.z*math.sin(opening)*math.cos(p)))
 bpy.ops.mesh.primitive_cone_add(vertices=48,radius1=.0008,radius2=.0061,depth=.014,location=base+Vector((.001,0,-.006)))
 o=put(bpy.context.object,'帽子 · 软牙 '+str(i+1),teethmat,'07');smooth(o)
 b=o.modifiers.new('布牙圆角','BEVEL');b.width=.0018;b.segments=4
for sign,label in [(1,'左'),(-1,'右')]:
 n=Vector((.28,sign*.84,.46)).normalized();p=HC+Vector((R.x*n.x,R.y*n.y,R.z*n.z))
 sphere('帽子 · '+label+'眼白',p,(.013,.010,.014),whitemat,'07')
 sphere('帽子 · '+label+'眼黑',p+Vector((.003,sign*.006,.001)),(.009,.007,.010),eyemat,'07')
 for j in range(3):
  x=-.013-j*.011;z=.257-j*.005
  yy=sign*R.y*math.sqrt(max(.1,1-((x-HC.x)/R.x)**2-((z-HC.z)/R.z)**2))
  path('帽子 · '+label+'鳃 '+str(j),[(x,yy,z+.004),(x-.003,yy+sign*.001,z),(x-.001,yy,z-.004)],.00095,gillmat,'07')
# Low, rounded dorsal fin.
outline=[(-.054,.299),(-.054,.315),(-.032,.338),(-.020,.337),(-.016,.327),(.005,.310)]
vs=[(x,s*.006,z) for s in (-1,1) for x,z in outline];n=len(outline)
fs=[tuple(range(n-1,-1,-1)),tuple(range(n,2*n))]+[(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
fin=meshobj('帽子 · 低背鳍',vs,fs,gray,'07');b=fin.modifiers.new('软背鳍圆角','BEVEL');b.width=.005;b.segments=5
# Matching cloth seam on rear cap.
for sign in (-1,1):
 pts=[]
 for t in [.7+i*.035 for i in range(50)]:
  p=sign*2.3;pts.append(HC+Vector((R.x*math.cos(t),R.y*math.sin(t)*math.sin(p),R.z*math.sin(t)*math.cos(p))))
 path('帽子 · 后侧缝线 '+str(sign),pts,.0003,trimat,'07')

# Component-level pivot objects keep the editable model easy to manipulate.
for key in ['01','02','03','04','05','06','07','08']:
 objects=list(collections[key].objects)
 pivot=bpy.data.objects.new(collections[key].name+' / 编辑控制',None);collections[key].objects.link(pivot);pivot.empty_display_size=.012
 pivot['说明']='整组外观编辑控制；非仿真关节'
 for o in objects:o.parent=pivot

# Store the source reference inside the blend file.
ref=Path('reference-not-distributed.png')
if ref.exists():
 im=bpy.data.images.load(str(ref));im.name='参考图 · 鲨鱼帽小鸡';im.pack()
scene.unit_settings.system='METRIC';scene.unit_settings.length_unit='MILLIMETERS'
scene.render.engine='BLENDER_EEVEE_NEXT';scene.render.resolution_x=1500;scene.render.resolution_y=1500;scene.render.resolution_percentage=100
scene.render.image_settings.file_format='PNG';scene.render.film_transparent=False
scene.eevee.taa_render_samples=96
scene.world=bpy.data.worlds.new('柔光摄影棚');scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs[0].default_value=(.82,.88,1,1);scene.world.node_tree.nodes['Background'].inputs[1].default_value=.28
scene.view_settings.view_transform='AgX';scene.view_settings.look='AgX - Medium High Contrast';scene.view_settings.exposure=-.6
bpy.ops.mesh.primitive_plane_add(size=200);put(bpy.context.object,'摄影棚地面',floormat,'09')
for name,loc,power,size in [('主柔光',(.38,-.42,.65),6,.5),('补光',(.2,.45,.40),3,.45),('轮廓光',(-.35,.12,.52),7,.35)]:
 d=bpy.data.lights.new(name,'AREA');d.energy=power;d.shape='DISK';d.size=size
 o=bpy.data.objects.new(name,d);collections['09'].objects.link(o);o.location=loc;o.rotation_euler=(Vector((0,0,.16))-o.location).to_track_quat('-Z','Y').to_euler()
camdata=bpy.data.cameras.new('外观相机');cam=bpy.data.objects.new('外观相机',camdata);collections['09'].objects.link(cam)
cam.location=(.60,-.78,.37);target=Vector((.004,0,.164));cam.rotation_euler=(target-cam.location).to_track_quat('-Z','Y').to_euler();camdata.type='ORTHO';camdata.ortho_scale=.400;camdata.clip_start=.001;scene.camera=cam
notes=bpy.data.texts.new('使用说明 · 先做外观')
notes.write('小鸡外观草案\n\n按参考图的大头、圆肚子、短腿比例在本机 Blender 建模。\n01 场景：戴鲨鱼帽。02 场景：小鸡本体。\n各部位按集合分别编辑，整组控制空物体可移动/旋转。\n所有绒毛是真实可编辑曲线；可在集合里隐藏细绒对象以提高编辑速度。\n参考图片已打包在文件内。\n这是外观造型，不是布料/物理/装配验证；尚未与 Microduck 硬件做精确贴合。\n')
collections['08'].hide_render=True
# Scene 02 links the same editable body, with the hat excluded and crest enabled.
bare=bpy.data.scenes.new('02 小鸡 · 不戴帽')
for key,col in collections.items():
 if key!='07':bare.collection.children.link(col)
bare.world=scene.world;bare.camera=cam;bare.unit_settings.system='METRIC';bare.unit_settings.length_unit='MILLIMETERS'
bare.render.engine=scene.render.engine;bare.render.resolution_x=1500;bare.render.resolution_y=1500;bare.render.resolution_percentage=100
bare.render.image_settings.file_format='PNG';bare.eevee.taa_render_samples=96
bare.view_settings.view_transform='AgX';bare.view_settings.look=scene.view_settings.look;bare.view_settings.exposure=scene.view_settings.exposure
# Use layer exclusion rather than collection-wide flags for per-scene variants.
collections['08'].hide_render=False
scene.view_layers[0].layer_collection.children[collections['08'].name].exclude=True
bpy.context.window.scene=scene
for screen in bpy.data.screens:
 for area in screen.areas:
  if area.type=='VIEW_3D':
   area.spaces.active.region_3d.view_perspective='CAMERA';area.spaces.active.overlay.show_overlays=False
   area.spaces.active.shading.type='MATERIAL';area.spaces.active.clip_start=.001
bpy.ops.object.select_all(action='DESELECT')
file=OUT/'chick_exterior.blend'
bpy.ops.wm.save_as_mainfile(filepath=str(file))
scene.render.filepath=str(OUT/'chick-with-shark-hat.png');bpy.ops.render.render(write_still=True)
bpy.context.window.scene=bare;bare.render.filepath=str(OUT/'chick-without-hat.png');bpy.ops.render.render(write_still=True)
bpy.context.window.scene=scene
# Save default opening view as the dressed version.
bpy.ops.wm.save_as_mainfile(filepath=str(file))
report={'blender_version':bpy.app.version_string,'file':str(file),'scenes':[s.name for s in bpy.data.scenes],
 'mesh_objects':sum(o.type=='MESH' for o in bpy.data.objects),'fur_curve_objects':sum(o.type=='CURVE' and '绒' in o.name for o in bpy.data.objects),
 'collections':[c.name for c in collections.values()],'reference_packed':bool(ref.exists()),'physics_verified':False,'hardware_fitted':False}
(OUT/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
print('CHICK_EXTERIOR_DONE',json.dumps(report,ensure_ascii=False))

