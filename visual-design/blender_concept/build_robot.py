"""Build the user's reference robot directly in Blender, without cloud services."""
import bpy, math, json, sys
from pathlib import Path
from mathutils import Vector
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from geometry import *
OUT=HERE/'output';OUT.mkdir(exist_ok=True)
RAD=math.pi/180
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
for sc in list(bpy.data.scenes)[1:]:bpy.data.scenes.remove(sc)
scene=bpy.context.scene;scene.name='01 - Articulated Robot'

ivory=material('Shell - warm porcelain',(.80,.735,.63),.08,.28)
purple=material('Panels - soft lavender',(.29,.16,.40),.15,.35)
coral=material('Foot bumper - coral',(.95,.23,.14),.05,.34)
black=material('Structure - graphite',(.023,.029,.031),.45,.27)
rubber=material('Sole - matte rubber',(.013,.017,.020),.02,.65)
silver=material('Fasteners - titanium',(.36,.39,.40),.85,.21)
glass=material('Lens - smoked glass',(.006,.012,.018),.55,.075)
lensblue=material('Lens coating',(.018,.047,.053),.62,.12)
floor_mat=material('Studio - warm white',(.89,.90,.92),0,.58)
rimwhite=material('Gaskets - warm grey',(.36,.33,.32),.2,.48)
status_mat=material('Status light',(.22,.71,.66),.2,.21)
p=status_mat.node_tree.nodes['Principled BSDF']
p.inputs['Emission Color'].default_value=(.12,.50,.43,1);p.inputs['Emission Strength'].default_value=1
nodes=rubber.node_tree.nodes
noise=nodes.new('ShaderNodeTexNoise');noise.inputs['Scale'].default_value=600;noise.inputs['Detail'].default_value=2
bump=nodes.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.24;bump.inputs['Distance'].default_value=.00035
rubber.node_tree.links.new(noise.outputs['Fac'],bump.inputs['Height'])
rubber.node_tree.links.new(bump.outputs['Normal'],nodes['Principled BSDF'].inputs['Normal'])

def screw(name,loc,parent,axis=(0,1,0),r=.0025):
    v=Vector(axis).normalized()
    cyl(name+' washer',loc,r*1.3,.0006,rimwhite,parent,axis,32,.00015)
    cyl(name+' head',Vector(loc)+v*.0005,r,.0012,silver,parent,axis,32,.0002)
    cyl(name+' hex socket',Vector(loc)+v*.00116,r*.43,.0002,black,parent,axis,6,0)

def joint_detail(name,loc,parent,s=1,size=.012,length=.026):
    p=Vector(loc);cyl(name+' motor drum',p,size,length,black,parent)
    for t in (-1,1):
        cyl(name+' bearing',p+Vector((0,t*(length/2+.001),0)),size*.86,.003,silver,parent)
        cyl(name+' flange',p+Vector((0,t*(length/2+.003),0)),size*.74,.002,black,parent)
    for i in range(6):
        a=i*math.tau/6;q=p+Vector((math.cos(a)*size*.48,s*(length/2+.0044),math.sin(a)*size*.48))
        cyl(name+' flange recess',q,.0011,.0005,rimwhite,parent,(0,s,0),16,0)

def foot(name,parent):
    for label,z,rx,ry,h,mat in [('rubber',-.018,.041,.033,.014,rubber),('bumper',-.009,.0412,.0332,.006,coral),('shell',-.0005,.039,.031,.013,ivory)]:
        o=cyl(name+' '+label,(.009,0,z),1,1,mat,parent,(0,0,1),96,0)
        o.scale=(rx,ry,h);bpy.context.view_layer.objects.active=o
        bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
        bevel(o,.003 if label!='bumper' else .0014,4)
    for i in range(44):
        a=math.tau*i/44
        for j in range(2):
            o=cube(name+' tread',(.009+.0405*math.cos(a),.0327*math.sin(a),-.020+j*.005),(.0028,.0039,.0033),rubber,parent,.00065)
            o.rotation_euler[2]=a
    cube(name+' ankle saddle',(-.001,0,.009),(.025,.024,.015),black,parent,.004)
    for y in (-.011,.011):screw(name+' top fastener',(.012,y,.0068),parent,(0,0,1),.0018)

def build_robot(prefix):
    root=empty(prefix+'ROOT',(0,0,.132));body=empty(prefix+'J_TORSO_PITCH',(0,0,0),root)
    root['purpose']='Editable concept rig; kinematic visualization only'
    root['reference_body_height_mm']=271.6;root['physics_verified']=False
    torso_shape=smooth_outline([(-.026,-.015),(-.036,.002),(-.028,.029),(.007,.034),(.030,.019),(.025,-.016),(.006,-.024)])
    plate(prefix+'TORSO ivory shell',torso_shape,0,.077,ivory,body,.006)
    cube(prefix+'TORSO internal spine',(-.006,0,.008),(.030,.067,.040),black,body,.005)
    face=cube(prefix+'TORSO lavender chest',(.028,0,-.003),(.005,.039,.025),purple,body,.005);face.rotation_euler[1]=-.12
    for y in (-.031,.031):screw(prefix+'Chest screw',(.026,y,.004),body,(1,0,0),.0017)
    for y in (-.009,-.003,.003,.009):cube(prefix+'Chest vent',(.0298,y,-.007),(.0007,.0011,.006),black,body,.0004)
    sphere(prefix+'Status light',(.030,0,.012),(.0012,.003,.0015),status_mat,body)
    hips=[];knees=[];ankles=[]
    for s,side in ((-1,'R'),(1,'L')):
        hip=empty(prefix+'J_HIP_'+side,(0,s*.050,0),root)
        knee=empty(prefix+'J_KNEE_'+side,(-.030,0,-.055),hip)
        ankle=empty(prefix+'J_ANKLE_'+side,(.034,0,-.051),knee)
        hips.append(hip);knees.append(knee);ankles.append(ankle)
        hip['axis']='Local Y; rigid curved upper link';knee['axis']='Local Y; rigid curved lower link';ankle['axis']='Local Y; round foot'
        joint_detail(prefix+side+' hip',(0,0,0),hip,s,.014,.030)
        joint_detail(prefix+side+' knee',(0,0,0),knee,s,.0105,.024)
        joint_detail(prefix+side+' ankle',(0,0,0),ankle,s,.009,.023)
        upper=[(0,0),(-.043,-.002),(-.057,-.041),(-.030,-.055)]
        lower=[(0,0),(-.022,-.020),(.035,-.037),(.034,-.051)]
        curved_link(prefix+side+' UPPER rigid curved spine',upper,.021,-s*.009,.008,black,hip)
        curved_link(prefix+side+' UPPER ivory load-bearing cheek',upper,.026,s*.009,.009,ivory,hip)
        curved_link(prefix+side+' UPPER lavender outer plate',upper,.023,s*.016,.0045,purple,hip)
        curved_link(prefix+side+' LOWER rigid curved spine',lower,.017,-s*.008,.008,black,knee)
        curved_link(prefix+side+' LOWER ivory load-bearing cheek',lower,.023,s*.009,.009,ivory,knee)
        for p in [(0,s*.019,0),(-.030,s*.019,-.055)]:screw(prefix+side+' upper axis screw',p,hip,(0,s,0),.0028)
        for p in [(0,s*.014,0),(.034,s*.014,-.051)]:screw(prefix+side+' lower axis screw',p,knee,(0,s,0),.0027)
        cube(prefix+side+' hip motor case',(.002,-s*.015,-.004),(.025,.025,.025),black,hip,.004)
        for z in (-.008,-.003,.002,.007):cube(prefix+side+' motor cooling rib',(-.012,-s*.015,z),(.003,.023,.0013),rimwhite,hip,.0003)
        path(prefix+side+' upper cable',[(x,-s*.014,z) for x,z in [(0,-.008),(-.015,-.013),(-.035,-.029),(-.031,-.047)]],.0016,black,hip)
        foot(prefix+side+' FOOT',ankle)
    neck=empty(prefix+'J_NECK_FOLD',(-.004,0,.021),body)
    head=empty(prefix+'J_HEAD_PITCH',(0,0,.033),neck)
    joint_detail(prefix+'Neck base',(0,0,0),neck,1,.010,.040)
    for s in (-1,1):
        curved_link(prefix+'Neck yoke',[(0,0),(-.005,.009),(-.005,.024),(0,.033)],.012,s*.015,.006,black,neck)
        screw(prefix+'Neck hinge',(0,s*.021,.032),neck,(0,s,0),.002)
    joint_detail(prefix+'Head hinge',(0,0,.032),neck,-1,.009,.045)
    headcenter=empty(prefix+'Head shell frame',(.003,0,.024),head)
    head_shape=smooth_outline([(-.039,-.025),(-.045,-.008),(-.039,.021),(-.019,.038),(.010,.036),(.037,.020),(.044,-.014),(.034,-.030),(-.013,-.034)])
    plate(prefix+'HEAD ivory shell',head_shape,0,.115,ivory,headcenter,.006)
    side_shape=smooth_outline([(-.034,-.024),(-.041,-.009),(-.035,.018),(-.020,.031),(-.001,.024),(.008,.006),(.006,-.022)])
    for s in (-1,1):
        plate(prefix+'HEAD side gasket',side_shape,s*.058,.0025,rimwhite,headcenter,.001)
        plate(prefix+'HEAD lavender side panel',side_shape,s*.060,.0035,purple,headcenter,.0018)
        for x,z in [(-.026,.023),(-.034,-.015),(-.001,-.016)]:screw(prefix+'Head panel screw',(x,s*.0624,z),headcenter,(0,s,0),.0019)
    eyeaxis=Vector((1,0,-.19)).normalized()
    for s in (-1,1):
        p=Vector((.041,s*.032,-.005))
        cyl(prefix+'Eye porcelain socket',p,.013,.004,ivory,headcenter,eyeaxis)
        cyl(prefix+'Eye dark bevel',p+eyeaxis*.002,.0108,.005,black,headcenter,eyeaxis)
        torus(prefix+'Eye metal ring',p+eyeaxis*.0047,.0091,.00065,silver,headcenter,eyeaxis)
        sphere(prefix+'Eye glass',p+eyeaxis*.006,(.0028,.0088,.0088),glass,headcenter)
        cyl(prefix+'Eye optical element',p+eyeaxis*.009,.0041,.0007,lensblue,headcenter,eyeaxis,48,.0002)
        sphere(prefix+'Eye pinpoint',p+eyeaxis*.0095+Vector((0,-.002,.0025)),(.0006,.001,.001),ivory,headcenter)
    cube(prefix+'Mouth dark recess',(.023,0,-.032),(.029,.065,.009),black,headcenter,.003)
    for s in (-1,1):
        o=cube(prefix+'Mouth coral pad',(.032,s*.017,-.036),(.021,.028,.009),coral,headcenter,.0028);o.rotation_euler[1]=-.16
    cube(prefix+'Jaw crossbar',(.017,0,-.040),(.018,.045,.008),black,headcenter,.003)
    loop=empty(prefix+'J_LOOP',(-.015,0,.035),headcenter)
    cube(prefix+'Loop socket',(0,0,0),(.013,.012,.010),black,loop,.002)
    path(prefix+'Lavender carry loop',[(-.010*math.sin(a),0,.014+.016*math.cos(a)) for a in [i*math.tau/64 for i in range(65)]],.0028,purple,loop)
    for s in (-1,1):
        path(prefix+'Dorsal seam',[(-.040,s*.024,-.010),(-.039,s*.024,.014),(-.024,s*.024,.034),(-.011,s*.024,.037)],.0005,rimwhite,headcenter)
    return {'root':root,'body':body,'hips':hips,'knees':knees,'ankles':ankles,'neck':neck,'head':head,'loop':loop}

POSES={
 'stand':{'body':0,'hip':0,'knee':0,'ankle':0,'neck':0,'head':0,'loop':0},
 'crouch':{'body':18,'hip':29,'knee':-70,'ankle':41,'neck':25,'head':-12,'loop':-25},
 'fold':{'body':30,'hip':30,'knee':-95,'ankle':20,'neck':35,'head':-10,'loop':-92}
}
def pose(rig,values,ground=True):
    for key in ('body','neck','head','loop'):rig[key].rotation_euler[1]=values[key]*RAD
    for key,part in [('hips','hip'),('knees','knee'),('ankles','ankle')]:
        for o in rig[key]:o.rotation_euler[1]=values[part]*RAD
    if ground:
        lo,hi=bounds(rig['root']);rig['root'].location.z-=lo.z
    bpy.context.view_layer.update()

def camera(name,location,target,scale,scn):
    d=bpy.data.cameras.new(name);o=bpy.data.objects.new(name,d);scn.collection.objects.link(o)
    o.location=location;o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler()
    d.type='ORTHO';d.ortho_scale=scale;d.lens=52;d.clip_start=.001;d.clip_end=30;scn.camera=o
    return o

def studio(scn):
    scn.unit_settings.system='METRIC';scn.unit_settings.length_unit='MILLIMETERS'
    scn.render.engine='BLENDER_EEVEE_NEXT';scn.render.resolution_x=1500;scn.render.resolution_y=1500
    scn.render.resolution_percentage=100;scn.render.image_settings.file_format='PNG';scn.render.film_transparent=False;scn.render.fps=30
    scn.world=bpy.data.worlds.new(scn.name+' World');scn.world.use_nodes=True
    scn.world.node_tree.nodes['Background'].inputs[0].default_value=(.82,.86,1,1)
    scn.world.node_tree.nodes['Background'].inputs[1].default_value=.45
    scn.view_settings.view_transform='AgX';scn.view_settings.look='AgX - Medium High Contrast';scn.view_settings.exposure=-1.0
    bpy.ops.mesh.primitive_plane_add(size=200)
    o=bpy.context.object;o.name='Studio floor';o.data.materials.append(floor_mat)
    for name,loc,power,size in [('Key',(.35,-.4,.65),45,.48),('Fill',(.2,.5,.4),25,.40),('Rim',(-.35,.1,.55),55,.36)]:
        d=bpy.data.lights.new(name,'AREA');d.energy=power;d.shape='DISK';d.size=size
        o=bpy.data.objects.new(name,d);scn.collection.objects.link(o);o.location=loc
        o.rotation_euler=(Vector((0,0,.12))-o.location).to_track_quat('-Z','Y').to_euler()

def bake_ground(scn,rig):
    # Presentation-only root placement; this is not a gravity/contact solver.
    samples=[]
    for frame in range(scn.frame_start,scn.frame_end+1):
        scn.frame_set(frame)
        lo,_=bounds(rig['root'])
        p=rig['root'].location.copy();p.z-=lo.z
        samples.append((frame,p))
    for frame,p in samples:
        rig['root'].location=p
        rig['root'].keyframe_insert('location',frame=frame)
    scn.frame_set(1)

rig=build_robot('A_');pose(rig,POSES['stand'])
lo,hi=bounds(rig['root'],False);factor=.2716/(hi.z-lo.z)
rig['root'].scale=(factor,)*3;pose(rig,POSES['stand'])
stand_bounds=bounds(rig['root']);body_bounds=bounds(rig['root'],False)
for frame,name in [(1,'stand'),(30,'stand'),(65,'crouch'),(100,'fold'),(130,'fold'),(170,'stand')]:
    scene.frame_set(frame);pose(rig,POSES[name])
    for o in [rig['body'],rig['neck'],rig['head'],rig['loop']]+rig['hips']+rig['knees']+rig['ankles']:o.keyframe_insert('rotation_euler',frame=frame)
    rig['root'].keyframe_insert('location',frame=frame)
for frame,name in [(1,'STAND'),(65,'CROUCH'),(100,'FOLDED'),(170,'STAND')]:scene.timeline_markers.new(name,frame=frame)
scene.frame_start=1;scene.frame_end=170;scene.frame_set(1)
bake_ground(scene,rig)
studio(scene);cam=camera('Camera - standing',(.52,-.68,.36),(0,0,.148),.39,scene)
notes=bpy.data.texts.new('READ ME - Concept and controls')
notes.write('LOCAL BLENDER CONCEPT\n\nBody: 271.6 mm high; carry loop additional.\nFrame 1: standing / 65: crouch / 100: folded / 170: standing.\nAll J_ joints rotate around local Y. Links remain rigid.\nAnimation is an arrangement study, NOT a dynamics or rolling test.\nMotor cases are illustrative, not the original hardware CAD.\nScene 02 presents identical parts in three joint poses.\n')
for area in bpy.context.screen.areas:
    if area.type=='VIEW_3D':
        area.spaces.active.region_3d.view_perspective='CAMERA'
        area.spaces.active.overlay.show_overlays=False
        area.spaces.active.shading.type='MATERIAL'
bpy.ops.object.select_all(action='DESELECT');rig['root'].select_set(True);bpy.context.view_layer.objects.active=rig['root']
bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'curved_robot.blend'))
scene.render.filepath=str(OUT/'standing.png');bpy.ops.render.render(write_still=True)
bpy.ops.object.select_all(action='DESELECT')
for o in descendants(rig['root']):o.select_set(True)
bpy.ops.export_scene.gltf(filepath=str(OUT/'robot.glb'),export_format='GLB',use_selection=True,export_animations=False,export_apply=True)
cam.location=(0,-.72,.18);cam.rotation_euler=(Vector((0,0,.145))-cam.location).to_track_quat('-Z','Y').to_euler();cam.data.ortho_scale=.35
scene.render.filepath=str(OUT/'side_structure.png');bpy.ops.render.render(write_still=True)
cam.location=(.52,-.68,.36);cam.rotation_euler=(Vector((0,0,.148))-cam.location).to_track_quat('-Z','Y').to_euler();cam.data.ortho_scale=.39

compare=bpy.data.scenes.new('02 - Pose Comparison');bpy.context.window.scene=compare
reports={}
for idx,name in enumerate(('stand','crouch','fold')):
    mapping={}
    for o in descendants(rig['root']):
        new=o.copy();new.animation_data_clear();new.name=name.upper()+'_'+o.name
        compare.collection.objects.link(new);mapping[o]=new
    for old,new in mapping.items():new.parent=mapping.get(old.parent)
    cr={k:([mapping[o] for o in v] if isinstance(v,list) else mapping[v]) for k,v in rig.items()}
    cr['root'].location=((idx-1)*.232,(idx-1)*.174,.132);pose(cr,POSES[name])
    lo,hi=bounds(cr['root'])
    reports[name]={'extent_mm':[round(x*1000,3) for x in hi-lo],'minimum_z_mm':round(lo.z*1000,6),'angles_deg':POSES[name]}
studio(compare);compare.render.resolution_x=2100;compare.render.resolution_y=1100
camera('Camera - comparison',(1.05,-1.4,.55),(0,0,.13),.89,compare)
compare.render.filepath=str(OUT/'comparison.png')
bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'curved_robot.blend'));bpy.ops.render.render(write_still=True)
report={'blender_version':bpy.app.version_string,'source':'local Blender script, no cloud service',
 'reference_body_height_mm':271.6,'actual_body_height_mm':round((body_bounds[1].z-body_bounds[0].z)*1000,3),
 'standing_total_extent_mm':[round(v*1000,3) for v in stand_bounds[1]-stand_bounds[0]],
 'robot_objects':len(descendants(rig['root'])),'articulated_joints':len([o for o in descendants(rig['root']) if 'J_' in o.name]),
 'poses':reports,'physics_tested':False,'hardware_CAD_fitted':False}
(OUT/'verification.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
bpy.context.window.scene=scene;scene.frame_set(1);scene.render.filepath=str(OUT/'standing.png')
bpy.ops.object.select_all(action='DESELECT');rig['root'].select_set(True);bpy.context.view_layer.objects.active=rig['root']
bpy.ops.wm.save_as_mainfile(filepath=str(OUT/'curved_robot.blend'))
print('LOCAL_MODEL_COMPLETE',json.dumps(report))

