"""A removable chick costume on the original Microduck: visuals only."""
from pathlib import Path
import contextlib
import io
import json
import sys
import xml.etree.ElementTree as ET
import numpy as np
import trimesh

sys.dont_write_bytecode = True
SOURCE = Path('D:/Microduck')
sys.path.insert(0, str(SOURCE))
from duck_sim import Simulation, DEFAULT_SCENE

HERE = Path(__file__).resolve().parent
OUT = HERE / 'model'
HEAD_C = np.array([.008, 0., .245])
HEAD_R = np.array([.075, .083, .071])
BODY_C = np.array([-.009, 0., .125])
BODY_R = np.array([.083, .088, .087])


def vec(values):
    return ' '.join(f'{float(v):.10g}' for v in values)


def egg(center, radii, subdivisions=4):
    mesh = trimesh.creation.icosphere(subdivisions=subdivisions)
    mesh.vertices = mesh.vertices * np.asarray(radii) + np.asarray(center)
    return mesh


def tube(points, radius, sides=10, closed=True):
    points = np.asarray(points)
    vertices = []
    for i, point in enumerate(points):
        prev = points[(i-1) % len(points)] if closed or i else points[0]
        following = points[(i+1) % len(points)] if closed or i < len(points)-1 else points[-1]
        tangent = following-prev
        tangent /= np.linalg.norm(tangent)
        helper = np.array([1., 0., 0.]) if abs(tangent[0]) < .8 else np.array([0., 1., 0.])
        normal = np.cross(tangent, helper); normal /= np.linalg.norm(normal)
        cross = np.cross(tangent, normal)
        for a in np.linspace(0, 2*np.pi, sides, endpoint=False):
            vertices.append(point + radius*(normal*np.cos(a)+cross*np.sin(a)))
    faces=[]
    for i in range(len(points) if closed else len(points)-1):
        j=(i+1)%len(points)
        for k in range(sides):
            a=i*sides+k; b=i*sides+(k+1)%sides
            c=j*sides+k; d=j*sides+(k+1)%sides
            faces.extend([(a,c,d),(a,d,b)])
    result=trimesh.Trimesh(vertices,faces,process=True)
    result.fix_normals()
    return result


def fuzz(center, radii, count, seed, accept=None, length=.0017):
    """Short, deterministic mesh fibers; no cloth dynamics or simulated hair."""
    rng=np.random.default_rng(seed); vertices=[]; faces=[]
    for _ in range(count):
        n=rng.normal(size=3); n/=np.linalg.norm(n)
        point=np.asarray(center)+np.asarray(radii)*n
        if accept is not None and not accept(point,n): continue
        normal=n/np.asarray(radii);normal/=np.linalg.norm(normal)
        helper=np.array([0.,0.,1.]) if abs(normal[2])<.9 else np.array([1.,0.,0.])
        u=np.cross(normal,helper);u/=np.linalg.norm(u);v=np.cross(normal,u)
        width=rng.uniform(.00025,.0005); height=rng.uniform(length*.5,length)
        start=len(vertices)
        for a in np.arange(3)*2*np.pi/3:
            vertices.append(point+width*(u*np.cos(a)+v*np.sin(a)))
        vertices.append(point+normal*height+u*height*.35)
        faces.extend([(start,start+1,start+3),(start+1,start+2,start+3),(start+2,start,start+3)])
    return trimesh.Trimesh(vertices,faces,process=False)


def hood_mesh(center, radii, opening=.91):
    vertices=[]; faces=[]; rows=38; cols=100
    for theta in np.linspace(opening,np.pi-.001,rows):
        for phi in np.linspace(0,2*np.pi,cols,endpoint=False):
            vertices.append(np.asarray(center)+np.asarray(radii)*[np.cos(theta),np.sin(theta)*np.sin(phi),np.sin(theta)*np.cos(phi)])
    for i in range(rows-1):
        for j in range(cols):
            a=i*cols+j; b=i*cols+(j+1)%cols; c=a+cols; d=b+cols
            faces.extend([(a,b,d),(a,d,c)])
    m=trimesh.Trimesh(vertices,faces,process=True);m.fix_normals();return m


def build():
    OUT.mkdir(parents=True,exist_ok=True)
    meshdir=OUT/'meshes';meshdir.mkdir(exist_ok=True)
    with contextlib.redirect_stdout(io.StringIO()): original=Simulation(posture='tempo')
    scene=ET.parse(DEFAULT_SCENE).getroot()
    source_robot=DEFAULT_SCENE.parent/scene.find('include').get('file')
    robot=ET.parse(source_robot).getroot()
    robot.set('model','Microduck chick visual costume')
    compiler=robot.find('compiler')
    original_assets=(source_robot.parent/compiler.get('meshdir','')).resolve()
    compiler.set('meshdir','.')
    asset=robot.find('asset')
    for entry in asset:
        if 'file' in entry.attrib:
            entry.set('file',str((original_assets/entry.get('file')).resolve()))
    colors={
        'yellow':(.98,.79,.32,1), 'cream':(1,.88,.53,1),
        'light':(1,.94,.72,1), 'peach':(1,.52,.31,1),
        'peachlight':(1,.66,.43,1), 'sole':(.12,.105,.095,1),
        'eyes':(.012,.016,.024,1), 'white':(.99,.98,.92,1),
        'blush':(1,.64,.42,1), 'gray':(.40,.44,.49,1),
        'graylight':(.56,.60,.64,1), 'gill':(.24,.28,.32,1),
    }
    for name, rgba in colors.items():
        ET.SubElement(asset,'material',name='chick_mat_'+name,rgba=vec(rgba),
                      specular='.8' if name=='eyes' else '.08',shininess='.85' if name=='eyes' else '.08')
    # Group 1 restores every original cosmetic part when the costume is hidden.
    hidden_bodies={'jaw_soft','ankle_left','ankle_right'}
    for body in robot.findall('.//body'):
        for g in body.findall('geom'):
            if g.get('class')=='visual' and body.get('name') in hidden_bodies:
                g.set('group','1')
    parts=[]
    def add(name,mesh,color,body='trunk_base',hood=False):
        if mesh.is_empty or not np.isfinite(mesh.vertices).all():raise ValueError(name)
        bid=original.model.body(body).id
        local=mesh.copy()
        local.vertices=(mesh.vertices-original.data.xpos[bid])@original.data.xmat[bid].reshape(3,3)
        prefix='shark_' if hood else 'chick_';name=prefix+name
        path=meshdir/(name+'.obj');local.export(path)
        ET.SubElement(asset,'mesh',name=name,file='meshes/'+path.name,smoothnormal='true')
        target=robot.find(f".//body[@name='{body}']")
        ET.SubElement(target,'geom',name=name,type='mesh',mesh=name,material='chick_mat_'+color,
                      group='5' if hood else '4',density='0',contype='0',conaffinity='0')
        parts.append({'name':name,'body':body,'group':5 if hood else 4,'bounds_world_m':mesh.bounds.tolist(),
                      'vertices':len(mesh.vertices),'faces':len(mesh.faces)})
    body_outer=egg(BODY_C,BODY_R)
    body_inner=egg(BODY_C,BODY_R-.0018)
    holes=[]
    for sign in (-1,1):
        hole=trimesh.creation.cylinder(radius=.032,height=.15,sections=48)
        hole.apply_translation([.006,sign*.048,.005]);holes.append(hole)
    body_shell=trimesh.boolean.difference([body_outer,body_inner,*holes],engine='manifold')
    add('body',body_shell,'yellow')
    add('body_down',fuzz(BODY_C,BODY_R,5500,13,lambda p,n:p[2]>.067,length=.0020),'cream')
    # A slightly lighter front bib, kept close to the body silhouette.
    bib=egg([.055,0,.14],[.025,.059,.052])
    add('bib',bib,'cream')
    add('bib_down',fuzz([.055,0,.14],[.025,.059,.052],1500,18,lambda p,n:n[0]>.05),'light')
    add('head',egg(HEAD_C,HEAD_R),'cream','jaw_soft')
    add('head_down',fuzz(HEAD_C,HEAD_R,4800,22,length=.0017),'light','jaw_soft')
    for sign,label in [(1,'left'),(-1,'right')]:
        y=sign*.035;z=.252
        x=HEAD_C[0]+HEAD_R[0]*np.sqrt(1-(y/HEAD_R[1])**2-((z-HEAD_C[2])/HEAD_R[2])**2)
        add('eye_rim_'+label,egg([x+.002,y,z],[.005,.014,.017]),'peachlight','jaw_soft')
        add('eye_'+label,egg([x+.006,y,z],[.008,.011,.013]),'eyes','jaw_soft')
        add('glint_'+label,egg([x+.0128,y-.003,z+.0045],[.0018,.0028,.003],2),'white','jaw_soft')
        add('glint_small_'+label,egg([x+.0135,y+.003,z-.003],[.001,.0014,.0014],2),'white','jaw_soft')
        add('cheek_'+label,egg([x-.001,y*1.35,.230],[.0035,.012,.007]),'blush','jaw_soft')
    add('beak_upper',egg([.091,0,.232],[.022,.017,.012]),'peachlight','jaw_soft')
    add('beak_lower',egg([.089,0,.224],[.017,.014,.005]),'peach','jaw_soft')
    # Small crest remains visible when H removes the gray shark hood.
    for i,(x,z) in enumerate([(-.005,.315),(.008,.318),(.019,.313)]):
        tuft=egg([x,0,z],[.009,.008,.016],3)
        add('crest_'+str(i),tuft,'yellow','jaw_soft')
    for sign,label in [(1,'left'),(-1,'right')]:
        center=np.array([.012,sign*.087,.146]);radii=np.array([.030,.011,.051])
        rotation=trimesh.transformations.rotation_matrix(sign*np.deg2rad(20),[1,0,0])
        wing=egg([0,0,0],radii);wing.apply_transform(rotation);wing.apply_translation(center)
        add('wing_'+label,wing,'cream')
        down=fuzz([0,0,0],radii,1400,32+(sign+1),length=.0017)
        down.apply_transform(rotation);down.apply_translation(center)
        add('wing_down_'+label,down,'light')
        # The original sole's neutral low point is 7.82 mm above world origin.
        y=sign*.0455;body='ankle_'+label
        sole=egg([.009,y,.0118],[.039,.033,.004],4)
        add('sole_'+label,sole,'sole',body)
        add('shoe_'+label,egg([.005,y,.025],[.035,.029,.015]),'peachlight',body)
        for j in range(3):
            toe_c=[.033,y+(j-1)*.018,.022]
            add(f'toe_{label}_{j}',egg(toe_c,[.019,.012,.011],3),'peachlight',body)
            add(f'toe_seam_{label}_{j}',egg([.045,toe_c[1],.021],[.006,.006,.001],2),'peach',body)
        cuff_pts=[[.002+.026*np.cos(t),y+.024*np.sin(t),.040] for t in np.linspace(0,2*np.pi,60,endpoint=False)]
        add('cuff_'+label,tube(cuff_pts,.003),'light',body)
    # The optional hood is a distinct visual group, always attached to the head.
    HC=HEAD_C+np.array([-.002,0,.004]);HR=HEAD_R+np.array([.009,.008,.009]);opening=.91
    add('hood',hood_mesh(HC,HR,opening),'gray','jaw_soft',True)
    add('hood_fuzz',fuzz(HC,HR,5500,70,lambda p,n:n[0]<np.cos(opening),length=.0016),'graylight','jaw_soft',True)
    lip=[]
    for p in np.linspace(0,2*np.pi,120,endpoint=False):
        lip.append(HC+HR*[np.cos(opening),np.sin(opening)*np.sin(p),np.sin(opening)*np.cos(p)])
    add('trim',tube(lip,.0037),'graylight','jaw_soft',True)
    for i,p in enumerate(np.linspace(-1.10,1.10,7)):
        base=HC+HR*[np.cos(opening),np.sin(opening)*np.sin(p),np.sin(opening)*np.cos(p)]
        tooth=trimesh.creation.cone(radius=.0057,height=.012,sections=24)
        direction=np.array([.28,-.2*np.sin(p),-1.]);direction/=np.linalg.norm(direction)
        T=trimesh.geometry.align_vectors([0,0,1],direction);T[:3,3]=base
        tooth.apply_transform(T);add('tooth_'+str(i),tooth,'white','jaw_soft',True)
    for sign,label in [(1,'left'),(-1,'right')]:
        normal=np.array([.20,sign*.84,.49]);normal/=np.linalg.norm(normal)
        p=HC+HR*normal
        add('eye_white_'+label,egg(p,[.014,.010,.014]),'white','jaw_soft',True)
        add('eye_'+label,egg(p+[.003,sign*.006,.001],[.010,.007,.010]),'eyes','jaw_soft',True)
        add('eye_glint_'+label,egg(p+[.006,sign*.011,.004],[.0025,.0018,.0025],2),'white','jaw_soft',True)
        for j in range(3):
            x=-.007-j*.012;z=.272-j*.005
            yn=sign*HR[1]*np.sqrt(max(.1,1-((x-HC[0])/HR[0])**2-((z-HC[2])/HR[2])**2))
            add(f'gill_{label}_{j}',tube([[x,yn,z+.004],[x-.003,yn+sign*.001,z],[x-.002,yn,z-.004]],.0015,8,False),'gill','jaw_soft',True)
    fin=trimesh.convex.convex_hull(np.array([[-.048,-.005,.314],[.003,-.005,.323],[-.034,-.003,.351],[-.048,.005,.314],[.003,.005,.323],[-.034,.003,.351]]))
    add('dorsal_fin',fin,'gray','jaw_soft',True)
    ET.indent(robot);ET.ElementTree(robot).write(OUT/'robot.xml',encoding='utf-8',xml_declaration=True)
    scene.find('include').set('file','robot.xml')
    ground=scene.find(".//material[@name='groundplane']")
    ground.attrib.pop('texture',None);ground.set('rgba','.80 .84 .86 1');ground.set('reflectance','.04')
    sky=scene.find(".//texture[@type='skybox']");sky.set('rgb1','.92 .95 .97');sky.set('rgb2','.92 .95 .97')
    scene.find('visual/rgba').set('haze','.92 .95 .97 1')
    global_view=scene.find('visual/global');global_view.set('offwidth','1600');global_view.set('offheight','1000')
    scene.find('visual/headlight').set('ambient','.35 .35 .35')
    ET.SubElement(scene.find('worldbody'),'light',name='chick_fill',pos='1 -2 2',dir='-1 2 -2',diffuse='.35 .35 .35',castshadow='false')
    ET.indent(scene);ET.ElementTree(scene).write(OUT/'scene.xml',encoding='utf-8',xml_declaration=True)
    manifest={'purpose':'visual outfit on actual original Microduck dynamics','costume_physics':'No added mass, inertia, collisions or cloth dynamics',
              'source_scene':str(DEFAULT_SCENE),'active_joints':original.model.nu,'parts':parts,
              'nominal_costumed_height_m':.351-.00782,'controls':{'V':'costume/original','H':'optional shark hood','X':'original contacts'}}
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    print(f'Built {len(parts)} outfit parts at {OUT / "scene.xml"}')

if __name__=='__main__':build()

