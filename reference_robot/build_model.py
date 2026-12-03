"""Reference robot prototype using original motors, new physical shell and supports.

The source robot is read only. Replaced shell masses are estimated from closed CAD
volumes and assumed densities, then new part inertias are combined explicitly.
"""
from pathlib import Path
import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
import trimesh

ROOT=Path('D:/Microduck')
SOURCE=ROOT/'vendor/microduck_rl/src/mjlab_microduck/robot/microduck'
OUTPUT=ROOT/'designs/reference_robot'
COLORS={'ivory':(.90,.875,.83,1),'lavender':(.66,.53,.75,1),'coral':(.96,.28,.19,1),
        'rubber':(.045,.05,.06,1),'metal':(.11,.12,.14,1),'lens':(.012,.022,.033,1),'glint':(.55,.66,.65,1)}

def vec(x):return ' '.join(f'{float(v):.12g}' for v in np.ravel(x))

def combine_inertias(items):
    mass=sum(item[0] for item in items)
    if mass<=0:raise ValueError('Total mass must be positive')
    center=sum(m*np.asarray(c) for m,c,_ in items)/mass
    inertia=np.zeros((3,3))
    for m,c,I in items:
        offset=np.asarray(c)-center
        inertia+=np.asarray(I)+m*(np.dot(offset,offset)*np.eye(3)-np.outer(offset,offset))
    return mass,center,inertia

def rounded_box(center,size,radius,subdivisions=2):
    size=np.asarray(size,dtype=float)
    if radius<=0 or 2*radius>=min(size):raise ValueError('Invalid rounding radius')
    sphere=trimesh.creation.icosphere(subdivisions=subdivisions,radius=radius)
    clouds=[]
    for sx in (-1,1):
        for sy in (-1,1):
            for sz in (-1,1):clouds.append(sphere.vertices+np.array([sx,sy,sz])*(size/2-radius))
    mesh=trimesh.convex.convex_hull(np.vstack(clouds));mesh.apply_translation(center)
    return mesh

def box(center,size):
    mesh=trimesh.creation.box(extents=size);mesh.apply_translation(center);return mesh

def cylinder(center,axis,radius,length,sections=40):
    transform=trimesh.geometry.align_vectors([0,0,1],np.asarray(axis)/np.linalg.norm(axis))
    transform[:3,3]=center
    return trimesh.creation.cylinder(radius=radius,height=length,sections=sections,transform=transform)

def oval(center,radii):
    mesh=trimesh.creation.icosphere(subdivisions=3)
    mesh.vertices=mesh.vertices*np.asarray(radii)+center
    return mesh

def hollow_box(center,size,radius,thickness,open_bottom=None):
    center=np.asarray(center);size=np.asarray(size)
    outer=rounded_box(center,size,radius)
    inner=rounded_box(center,size-2*thickness,max(.001,radius-thickness))
    cutters=[outer,inner]
    if open_bottom is not None:
        location,extent=open_bottom;cutters.append(box(location,extent))
    result=trimesh.boolean.difference(cutters,engine='manifold')
    result.fix_normals();return result

def face_colliders(center,size,thickness,radius,bottom=True):
    """Thin face patches plus convex corner caps; cavity remains open.

    Rounded-edge contact is approximated conservatively by corner caps; these
    are documented proxies, not an exact concave collision calculation.
    """
    center=np.asarray(center);size=np.asarray(size);parts=[]
    for axis in range(3):
        for sign in (-1,1):
            if axis==2 and sign==-1 and not bottom:continue
            ext=size.copy()-radius*.65;ext[axis]=thickness
            pos=center.copy();pos[axis]+=sign*(size[axis]-thickness)/2
            parts.append(box(pos,ext))
    for sx in (-1,1):
        for sy in (-1,1):
            for sz in (-1,1):
                if sz==-1 and not bottom:continue
                pos=center+np.array([sx,sy,sz])*(size/2-radius)
                parts.append(oval(pos,[radius]*3))
    return parts

def curved_plate(start,end,y,width,thickness,bend):
    """A closed thin curved structural side plate in the XZ plane."""
    start=np.asarray(start);end=np.asarray(end)
    control=(start+end)/2+np.array([bend,0])
    t=np.linspace(0,1,28)
    center=(1-t[:,None])**2*start+2*(1-t[:,None])*t[:,None]*control+t[:,None]**2*end
    tangent=2*(1-t[:,None])*(control-start)+2*t[:,None]*(end-control)
    normal=np.column_stack([-tangent[:,1],tangent[:,0]])
    normal/=np.linalg.norm(normal,axis=1)[:,None]
    vertices=[]
    for offset in (-thickness/2,thickness/2):
        for c,n in zip(center,normal):
            for sign in (-1,1):
                point=c+sign*width/2*n;vertices.append([point[0],y+offset,point[1]])
    N=len(t)*2;faces=[]
    for i in range(len(t)-1):
        a=2*i;b=a+2
        faces.extend([(a,b,b+1),(a,b+1,a+1),(a+N,b+1+N,b+N),(a+N,a+1+N,b+1+N)])
        for j in (0,1):faces.extend([(a+j,a+j+N,b+j+N),(a+j,b+j+N,b+j)])
    for a in (0,N-2):faces.extend([(a,a+1,a+1+N),(a,a+1+N,a+N)])
    mesh=trimesh.Trimesh(vertices,faces,process=True);mesh.fix_normals()
    return mesh

def rounded_panel(center,size,radius,thickness,axis=1):
    """Convex rounded outline extruded without limiting its corner by thickness."""
    a,b=np.asarray(size)/2;points=[]
    for cx,cy,angle in [(a-radius,b-radius,0),(-a+radius,b-radius,90),(-a+radius,-b+radius,180),(a-radius,-b+radius,270)]:
        for theta in np.deg2rad(np.linspace(angle,angle+90,12,endpoint=False)):
            points.append([cx+radius*np.cos(theta),cy+radius*np.sin(theta)])
    points=np.asarray(points);n=len(points);verts=[]
    for depth in (-thickness/2,thickness/2):
        for u,v in points:verts.append([u,depth,v] if axis==1 else [u,v,depth])
    verts.extend([[0,-thickness/2,0] if axis==1 else [0,0,-thickness/2],[0,thickness/2,0] if axis==1 else [0,0,thickness/2]])
    faces=[]
    for i in range(n):
        j=(i+1)%n;faces.extend([(2*n,j,i),(2*n+1,n+i,n+j),(i,j,n+j),(i,n+j,n+i)])
    mesh=trimesh.Trimesh(np.asarray(verts)+center,faces,process=True);mesh.fix_normals();return mesh

def oval_loft(center,rx,ry,profile):
    n=64;vertices=[]
    for z,r in profile:
        for theta in np.linspace(0,2*np.pi,n,endpoint=False):vertices.append([rx*r*np.cos(theta),ry*r*np.sin(theta),z])
    vertices.extend([[0,0,profile[0][0]],[0,0,profile[-1][0]]]);faces=[];layers=len(profile)
    for layer in range(layers-1):
        for i in range(n):
            j=(i+1)%n;a=layer*n+i;b=layer*n+j
            faces.extend([(a,b,b+n),(a,b+n,a+n)])
    for i in range(n):
        j=(i+1)%n;faces.extend([(layers*n,j,i),(layers*n+1,(layers-1)*n+i,(layers-1)*n+j)])
    mesh=trimesh.Trimesh(np.asarray(vertices)+center,faces,process=True);mesh.fix_normals();return mesh

def superellipsoid(center,size,power=3.,subdivisions=3):
    mesh=trimesh.creation.icosphere(subdivisions=subdivisions)
    directions=mesh.vertices
    scale=np.sum(np.abs(directions)**power,axis=1)**(1/power)
    mesh.vertices=directions/scale[:,None]*(np.asarray(size)/2)+center
    return mesh

def rounded_head(center,size,thickness):
    outer=superellipsoid(center,size,subdivisions=4)
    inner=superellipsoid(center,np.asarray(size)-2*thickness,subdivisions=4)
    opening=box([.005,0,.207],[.072,.066,.025])
    shell=trimesh.boolean.difference([outer,inner,opening],engine='manifold')
    coarse=superellipsoid(center,size,subdivisions=2)
    inside=superellipsoid(center,np.asarray(size)-2*thickness,subdivisions=2)
    colliders=[]
    for face in coarse.faces:
        vertices=coarse.vertices[face];mean=vertices.mean(0)
        if mean[2]<.221 and abs(mean[0]-.005)<.041 and abs(mean[1])<.038:continue
        colliders.append(trimesh.convex.convex_hull(np.vstack([vertices,inside.vertices[face]])))
    return shell,colliders

class Builder:
    def __init__(self,output,wall_mm=1.2,conservative=False):
        self.output=Path(output);self.meshdir=self.output/'meshes';self.meshdir.mkdir(parents=True,exist_ok=True)
        self.wall=wall_mm/1000
        if not .0007<=self.wall<=.003:raise ValueError('wall thickness out of prototype range')
        self.model=mujoco.MjModel.from_xml_path(str(SOURCE/'scene.xml'));self.data=mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model,self.data,self.model.key('STAND').id)
        self.data.qpos[2]=.125;mujoco.mj_forward(self.model,self.data)
        self.conservative=conservative;self.removed_parts=[]
        self.robot=ET.parse(SOURCE/'robot_groundcontact.xml').getroot()
        self.robot.find('compiler').set('meshdir',str(SOURCE/'assets'))
        self.asset=self.robot.find('asset');self.parts=[];self.mass_items={}
        for name,rgba in COLORS.items():ET.SubElement(self.asset,'material',name='ref_'+name,rgba=vec(rgba),specular='.4' if name=='lens' else '.18',shininess='.65' if name=='lens' else '.28')
        for bid in range(1,self.model.nbody):
            R=self.data.xmat[bid].reshape(3,3)
            Q=np.zeros(9);mujoco.mju_quat2Mat(Q,self.model.body_iquat[bid]);Q=Q.reshape(3,3)
            self.mass_items[self.model.body(bid).name]=[(float(self.model.body_mass[bid]),self.model.body_ipos[bid].copy(),Q@np.diag(self.model.body_inertia[bid])@Q.T)]
        # Original active hardware is retained. Old cosmetic skin and foot shapes
        # are replaced. Their closed CAD volumes provide a density-based mass estimate.
        replaced={'top_head_shell','bottom_head_shell','face_part','lens','noenoeil','jaw','jaw_soft','m12_lens_holder','soft_mouth_top','left_shell','right_shell','foot_left','foot_right','sole_left','sole_right'}
        removable={'top_head_shell','bottom_head_shell','face_part','jaw','jaw_soft','left_shell','right_shell','foot_left','foot_right','sole_left','sole_right'}
        if not conservative:
            for gi in range(self.model.ngeom):
                if self.model.geom_group[gi]!=2 or self.model.geom_type[gi]!=mujoco.mjtGeom.mjGEOM_MESH:continue
                mid=int(self.model.geom_dataid[gi]);name=self.model.mesh(mid).name
                if name not in removable:continue
                ma=int(self.model.mesh_vertadr[mid]);mn=int(self.model.mesh_vertnum[mid]);fa=int(self.model.mesh_faceadr[mid]);fn=int(self.model.mesh_facenum[mid])
                Q=np.zeros(9);mujoco.mju_quat2Mat(Q,self.model.geom_quat[gi]);Q=Q.reshape(3,3)
                vertices=self.model.mesh_vert[ma:ma+mn]@Q.T+self.model.geom_pos[gi]
                old=trimesh.Trimesh(vertices,self.model.mesh_face[fa:fa+fn],process=True);old.fix_normals()
                if not old.is_watertight:raise ValueError('Cannot subtract open original mesh '+name)
                old.density=1100. if name.startswith('sole_') or name=='jaw_soft' else 1250.
                body=self.model.body(int(self.model.geom_bodyid[gi])).name
                self.mass_items[body].append((-float(old.mass),old.center_mass.copy(),-old.moment_inertia.copy()))
                self.removed_parts.append({'name':name,'body':body,'mass_kg':float(old.mass),'density_kg_m3':old.density,'method':'Closed original CAD mesh volume; material density is an engineering assumption'})
        for body in self.robot.findall('.//worldbody//body'):
            for geom in list(body.findall('geom')):
                mesh=geom.get('mesh','')
                if mesh in replaced:body.remove(geom)
                elif geom.get('class')=='visual':
                    material='metal' if any(s in mesh for s in ['xl330','bearing','pcb','battery','np_f970']) else 'rubber'
                    geom.set('material','ref_'+material);geom.attrib.pop('rgba',None)
        self.transforms={self.model.body(i).name:(self.data.xpos[i].copy(),self.data.xmat[i].reshape(3,3).copy()) for i in range(1,self.model.nbody)}

    def reference_head(self):
        # Preserve the author's asymmetric sagittal rolling contour, while
        # widening the new shell laterally. Visual and contacts share the hull.
        clouds=[]
        for gi in range(self.model.ngeom):
            if self.model.geom_group[gi]!=2 or self.model.geom_type[gi]!=mujoco.mjtGeom.mjGEOM_MESH:continue
            mid=int(self.model.geom_dataid[gi])
            if self.model.mesh(mid).name not in {'top_head_shell','bottom_head_shell','jaw'}:continue
            start=self.model.mesh_vertadr[mid];count=self.model.mesh_vertnum[mid]
            clouds.append(self.model.mesh_vert[start:start+count]@self.data.geom_xmat[gi].reshape(3,3).T+self.data.geom_xpos[gi])
        vertices=np.vstack(clouds);vertices[:,1]*=1.30
        directions=trimesh.creation.icosphere(subdivisions=3).vertices
        selected=np.unique(np.argmax(vertices@directions.T,axis=0))
        outer=trimesh.convex.convex_hull(vertices[selected]);center=outer.bounds.mean(0)
        inner=outer.copy();scale=1-2*self.wall/outer.extents
        inner.vertices=(inner.vertices-center)*scale+center
        opening=box([.005,0,.207],[.072,.066,.034])
        shell=trimesh.boolean.difference([outer,inner,opening],engine='manifold')
        colliders=[]
        for face in outer.faces:
            mean=outer.vertices[face].mean(0)
            if mean[2]<.224 and abs(mean[0]-.005)<.038 and abs(mean[1])<.035:continue
            colliders.append(trimesh.convex.convex_hull(np.vstack([outer.vertices[face],inner.vertices[face]])))
        self.head_planes=np.column_stack([outer.face_normals,-np.einsum('ij,ij->i',outer.face_normals,outer.triangles[:,0])])
        return shell,colliders

    def head_surface(self,point,axis,sign=1):
        plane=self.head_planes;selection=plane[:,axis]*sign>1e-7
        selected=plane[selection];q=np.asarray(point,dtype=float).copy();q[axis]=0
        limits=-(selected[:,:3]@q+selected[:,3])/selected[:,axis]
        return float(np.min(limits) if sign==1 else np.max(limits))

    def hardware_bounds(self,body,names,margin=.001):
        bounds=[]
        for gi in range(self.model.ngeom):
            if self.model.geom_group[gi]!=2 or self.model.geom_type[gi]!=mujoco.mjtGeom.mjGEOM_MESH:continue
            if self.model.body(int(self.model.geom_bodyid[gi])).name!=body:continue
            mid=int(self.model.geom_dataid[gi]);name=self.model.mesh(mid).name
            if not any(token in name for token in names):continue
            start=self.model.mesh_vertadr[mid];count=self.model.mesh_vertnum[mid]
            vertices=self.model.mesh_vert[start:start+count]@self.data.geom_xmat[gi].reshape(3,3).T+self.data.geom_xpos[gi]
            bounds.append(np.array([vertices.min(0)-margin,vertices.max(0)+margin]))
        if not bounds:raise ValueError('Hardware not found '+body+' '+str(names))
        return bounds

    def cut_clearance(self,mesh,bounds):
        cutters=[box(b.mean(0),b[1]-b[0]) for b in bounds]
        result=trimesh.boolean.difference([mesh]+cutters,engine='manifold')
        result.fix_normals();return result

    def foot_contacts(self,cap,well):
        # Partition a concave ankle opening into convex peripheral patches.
        # MuJoCo's single mesh hull would incorrectly fill the motor well.
        b=cap.bounds;xs=[b[0,0]-.001,well[0,0],well[1,0],b[1,0]+.001]
        ys=[b[0,1]-.001,well[0,1],well[1,1],b[1,1]+.001];parts=[]
        xs=sorted(set(np.clip(xs,b[0,0]-.001,b[1,0]+.001)));ys=sorted(set(np.clip(ys,b[0,1]-.001,b[1,1]+.001)))
        for x0,x1 in zip(xs[:-1],xs[1:]):
            for y0,y1 in zip(ys[:-1],ys[1:]):
                if min(x1-x0,y1-y0)<1e-6:continue
                slab=box([(x0+x1)/2,(y0+y1)/2,b[:,2].mean()],[x1-x0,y1-y0,np.ptp(b[:,2])+.002])
                patch=trimesh.boolean.intersection([cap,slab],engine='manifold')
                if patch.is_empty or np.min(patch.extents)<1e-7:continue
                triangles=patch.triangles
                volume=np.einsum('ij,ij->i',triangles[:,0],np.cross(triangles[:,1],triangles[:,2])).sum()/6
                if abs(volume)>1e-12:parts.append(patch.convex_hull)
        return parts

    def add(self,name,mesh,material,body='trunk_base',density=1250.,colliders=None):
        if not mesh.is_watertight or abs(mesh.volume)<1e-12:raise ValueError('Invalid solid '+name)
        if mesh.volume<0:mesh.invert()
        position,rotation=self.transforms[body]
        local=mesh.copy();local.vertices=(local.vertices-position)@rotation
        local.density=density
        mass=float(local.mass);com=local.center_mass;inertia=local.moment_inertia
        if mass<=0 or np.linalg.eigvalsh(inertia).min()<=0:raise ValueError('Invalid physical properties '+name)
        self.mass_items.setdefault(body,[]).append((mass,com.copy(),inertia.copy()))
        path=self.meshdir/(name+'.obj');local.export(path)
        asset_name='ref_'+name
        ET.SubElement(self.asset,'mesh',name=asset_name,file=str(path),smoothnormal='true')
        target=self.robot.find(f".//body[@name='{body}']")
        ET.SubElement(target,'geom',name=asset_name,mesh=asset_name,type='mesh',material='ref_'+material,group='2',contype='0',conaffinity='0',density='0')
        collider_names=[]
        for n,collision in enumerate(colliders if colliders is not None else [mesh]):
            collision=collision.copy();collision.vertices=(collision.vertices-position)@rotation
            cpath=self.meshdir/(name+f'_collision_{n}.obj');collision.export(cpath)
            cname=f'ref_{name}_collision_{n}';ET.SubElement(self.asset,'mesh',name=cname,file=str(cpath))
            ET.SubElement(target,'geom',name=cname,mesh=cname,type='mesh',group='3',contype='4',conaffinity='5',density='0',rgba='.15 .7 .3 .25',friction='.8 .005 .0001')
            collider_names.append(cname)
        self.parts.append({'name':name,'body':body,'material':material,'density_kg_m3':density,'mass_kg':mass,'center_body_m':com.tolist(),'bounds_design_world_m':mesh.bounds.tolist(),'collision_geoms':collider_names})

    def bolt(self,name,center,side,body):
        self.add(name,cylinder(center,[0,side,0],.003,.0012),'metal',body,density=2800.)

    def design(self):
        t=self.wall
        # Broad rounded head retains the original camera and motor envelope.
        hc=np.array([.012,0,.2475]);hs=np.array([.126,.120,.069]);radius=.023
        head,head_contacts=self.reference_head()
        self.add('head_shell',head,'ivory','jaw_soft',colliders=head_contacts)
        for side,label in ((1,'left'),(-1,'right')):
            panel=rounded_panel([-.005,side*.0605,.247],[.054,.027],.008,.0012).subdivide().subdivide()
            for v in panel.vertices:
                offset=v[1]-side*.0605
                v[1]=self.head_surface(v,1,side)+side*.0008+offset
            panel.fix_normals()
            self.add('head_side_'+label,panel,'lavender','jaw_soft')
            for i,(x,z) in enumerate([(-.022,.251),(.014,.251),(-.011,.238)]):
                y=self.head_surface([x,0,z],1,side)+side*.002
                self.bolt(f'head_bolt_{label}_{i}',[x,y,z],side,'jaw_soft')
            eyex=self.head_surface([0,side*.034,.245],0)
            eye_center=np.array([eyex,side*.034,.245])
            self.add('eye_ring_'+label,cylinder(eye_center,[1,0,0],.012,.003),'metal','jaw_soft',density=1100)
            self.add('eye_'+label,oval(eye_center+[.0025,0,0],[.004,.0105,.0105]),'lens','jaw_soft',density=1100)
            self.add('eye_glint_'+label,oval(eye_center+[.006,-.002,.003],[.0005,.0018,.0018]),'glint','jaw_soft',density=1100)
            # Short coral jaw pad follows the original head assembly, not a beak.
            self.add('jaw_pad_'+label,rounded_box([self.head_surface([0,side*.018,.227],0),side*.018,.227],[.007,.024,.006],.002),'coral','jaw_soft',density=1100)
        # A compact shell above the hip motors, with a large moving-neck opening.
        bc=np.array([-.006,0,.144]);bs=np.array([.091,.076,.049]);br=.011
        torso=hollow_box(bc,bs,br,t,([.023,0,.172],[.055,.044,.045]))
        torso_clearance=self.hardware_bounds('trunk_base',['np_f970','bearing','pcb'],margin=.001)
        torso_clearance+=self.hardware_bounds('yaw2roll',['bearing'],margin=.001)
        torso_clearance+=self.hardware_bounds('bearing_roll',['bearing'],margin=.001)
        sweep_path=Path(__file__).with_name('rolling_clearance_cutouts.json')
        if not sweep_path.is_file():raise FileNotFoundError(sweep_path)
        sweep=json.loads(sweep_path.read_text(encoding='utf-8'))
        torso_clearance += [np.asarray(c['bounds_design_world_m']) for c in sweep['cutouts']]
        torso=self.cut_clearance(torso,torso_clearance)
        # Thin triangular prisms follow the cut shell rather than refilling its
        # concave clearance openings with MuJoCo's implicit convex hull.
        coll=[]
        for triangle,normal,area in zip(torso.triangles,torso.face_normals,torso.area_faces):
            if area<1e-8:continue
            coll.append(trimesh.convex.convex_hull(np.vstack([triangle,triangle-normal*.0003])))
        self.add('torso_shell',torso,'ivory',colliders=coll)
        self.add('chest_panel',rounded_box([.040,0,.137],[.002,.045,.025],.0008),'lavender')
        # Rear rollover runners protect the original battery, leaving its volume intact.
        for side,label in ((1,'left'),(-1,'right')):
            spine=curved_plate([-.048,.162],[-.048,.087],side*.024,.007,.003,-.009)
            self.add('back_runner_'+label,spine,'lavender')
        # Curved side plates tie into each existing leg segment independently.
        for side,label,upper,lower,ankle in ((1,'left','upper_leg_left','leg','ankle_left'),(-1,'right','upper_leg_right','leg_2','ankle_right')):
            hip=self.data.xanchor[self.model.joint(label+'_hip_pitch').id][[0,2]]
            knee=self.data.xanchor[self.model.joint(label+'_knee').id][[0,2]]
            foot=self.data.xanchor[self.model.joint(label+'_ankle').id][[0,2]]
            self.add('thigh_arc_'+label,curved_plate(hip,knee,side*.073,.020,.0024,-.019),'lavender',upper)
            self.add('shin_arc_'+label,curved_plate(knee,foot,side*.0695,.013,.0024,-.016),'ivory',lower)
            for n,point in enumerate([hip,knee]):self.bolt(f'thigh_pivot_{label}_{n}',[point[0],side*.075,point[1]],side,upper)
            self.bolt('ankle_pivot_'+label,[foot[0],side*.0715,foot[1]],side,lower)
            fc=np.array([.007,side*.042,.0135])
            outer=oval_loft(fc,.033,.027,[(-.0065,.85),(-.0045,1),(.004,1),(.0065,.90)])
            cavity=oval_loft(fc+[0,0,.002],.030,.024,[(-.006,1),(.009,1)])
            sole=trimesh.boolean.difference([outer,cavity],engine='manifold')
            self.add('sole_'+label,sole,'rubber',ankle,density=1100,colliders=[outer])
            rimc=fc+[0,0,.006]
            rim_outer=oval_loft(rimc,.033,.027,[(-.002,.98),(0,1),(.002,.98)])
            rim_inner=oval_loft(rimc,.030,.024,[(-.004,1),(.004,1)])
            rim=trimesh.boolean.difference([rim_outer,rim_inner],engine='manifold')
            self.add('sole_rim_'+label,rim,'coral',ankle,density=1100,colliders=[rim_outer])
            capc=fc+[0,0,.011]
            cap_outer=oval_loft(capc,.030,.024,[(-.005,1),(0,.98),(.005,.8),(.007,.55)])
            cap_inner=oval_loft(capc+[0,0,-.002],.028,.022,[(-.006,1),(0,.97),(.005,.6)])
            cap=trimesh.boolean.difference([cap_outer,cap_inner],engine='manifold')
            ankle_bounds=self.hardware_bounds(lower,['xl330'],margin=.001)+self.hardware_bounds(ankle,['bearing'],margin=.001)
            well=np.array([np.min([b[0] for b in ankle_bounds],axis=0),np.max([b[1] for b in ankle_bounds],axis=0)])
            well[0,2]=cap.bounds[0,2]-.001;well[1,2]=cap.bounds[1,2]+.001
            cap=self.cut_clearance(cap,[well])
            self.add('foot_cap_'+label,cap,'ivory',ankle,colliders=self.foot_contacts(cap,well))
        # No new motor: spring-hinged top loop yields backward on contact.
        parent='jaw_soft';pivot=np.array([-.018,0,self.head_surface([-.018,0,0],2)+.0015]);pos,R=self.transforms[parent]
        target=self.robot.find(f".//body[@name='{parent}']")
        child=ET.SubElement(target,'body',name='ref_loop',pos=vec((pivot-pos)@R))
        ET.SubElement(child,'joint',name='ref_loop_hinge',type='hinge',axis=vec(np.array([0,1,0])@R),range='-1.65 .15',damping='.001',stiffness='.008',springref='0',armature='.000001')
        self.transforms['ref_loop']=(pivot,R.copy())
        ring=trimesh.creation.torus(major_radius=.0115,minor_radius=.0017,major_sections=40,minor_sections=10)
        transform=trimesh.transformations.rotation_matrix(np.pi/2,[1,0,0]);ring.apply_transform(transform)
        ring.vertices[:,2]*=1.15;ring.apply_translation(pivot+[0,0,.014])
        proxies=[]
        for theta in np.linspace(0,2*np.pi,20,endpoint=False):
            center=pivot+np.array([.0115*np.cos(theta),0,.014+.013225*np.sin(theta)])
            proxies.append(oval(center,[.0025,.0017,.0025]))
        self.add('folding_loop',ring,'lavender','ref_loop',density=1100,colliders=proxies)
        self.add('loop_mount',rounded_box(pivot+[0,0,-.001],[.011,.009,.004],.0015),'metal','jaw_soft',density=1250)

    def save(self):
        for body,items in self.mass_items.items():
            target=self.robot.find(f".//body[@name='{body}']")
            mass,center,inertia=combine_inertias(items)
            if np.linalg.eigvalsh(inertia).min()<=0:raise ValueError('Nonpositive combined inertia '+body)
            inertial=target.find('inertial')
            if inertial is None:inertial=ET.SubElement(target,'inertial')
            inertial.attrib.clear();inertial.set('pos',vec(center));inertial.set('mass',str(mass))
            inertial.set('fullinertia',vec([inertia[0,0],inertia[1,1],inertia[2,2],inertia[0,1],inertia[0,2],inertia[1,2]]))
        ET.indent(self.robot);ET.ElementTree(self.robot).write(self.output/'robot.xml',encoding='utf-8',xml_declaration=True)
        scene=ET.parse(SOURCE/'scene.xml').getroot();scene.find('include').set('file','robot.xml')
        key=scene.find('keyframe')
        if key is not None:scene.remove(key)
        ground=scene.find(".//material[@name='groundplane']");ground.attrib.pop('texture',None);ground.set('rgba','.88 .89 .90 1');ground.set('reflectance','.05')
        sky=scene.find(".//texture[@type='skybox']");sky.set('rgb1','.96 .97 .98');sky.set('rgb2','.92 .94 .97')
        scene.find('visual/rgba').set('haze','.93 .95 .97 1')
        ET.SubElement(scene.find('worldbody'),'light',name='reference_fill',pos='1 -2 2',dir='-1 2 -2',diffuse='.4 .4 .4',castshadow='false')
        ET.indent(scene);path=self.output/'scene.xml';ET.ElementTree(scene).write(path,encoding='utf-8',xml_declaration=True)
        report={'name':'Reference robot / original hardware prototype','original_mass_kg':float(self.model.body_mass.sum()),'added_mass_kg':sum(p['mass_kg'] for p in self.parts),'wall_mm':self.wall*1000,'removed_mass_kg':sum(p['mass_kg'] for p in self.removed_parts),'net_added_mass_kg':sum(p['mass_kg'] for p in self.parts)-sum(p['mass_kg'] for p in self.removed_parts),'removed_parts':self.removed_parts,'mass_assumption':('Conservative original mass plus all new parts' if self.conservative else 'Subtract discarded watertight original cosmetic CAD meshes at assumed plastic1250/soft1100 kg/m3; add new parts from their CAD volumes. Motors and electronics unchanged. Material density must be validated physically.'),'collision_assumption':'Head visual and triangular shell contacts share an asymmetric hull derived from the original rolling silhouette, widened by 30% laterally, with open neck aperture. Torso uses thin triangular prisms following the swept-clearance cut shell; soles use external envelopes and foot caps use peripheral patches around open motor wells. Hardware openings are checked at reference standing pose; full swept assembly clearance is not certified.','mechanism':'Original 14 driven joint locations and motors retained in this prototype; new segmented shell, side plates, rollover runners, rounded feet, and one passive spring loop hinge.','source_sha256':hashlib.sha256((SOURCE/'robot_groundcontact.xml').read_bytes()).hexdigest(),'parts':self.parts}
        (self.output/'parts.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        model=mujoco.MjModel.from_xml_path(str(path))
        print(f'Built {len(self.parts)} new physical parts; mass {model.body_mass.sum()*1000:.1f} g; {model.nu} motors + passive loop')
        return path

def build(output=OUTPUT,wall_mm=1.2,conservative=False):
    builder=Builder(output,wall_mm,conservative);builder.design();return builder.save()

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=OUTPUT);parser.add_argument('--wall-mm',type=float,default=1.2)
    parser.add_argument('--conservative',action='store_true')
    args=parser.parse_args();build(args.output,args.wall_mm,args.conservative)
