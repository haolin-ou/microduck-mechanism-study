"""Reusable local Blender geometry helpers; all units are metres."""
import bpy
import math
from mathutils import Vector

def material(name,color,metallic=0,rough=.35):
    m=bpy.data.materials.new(name);m.diffuse_color=(*color,1);m.use_nodes=True
    p=m.node_tree.nodes.get('Principled BSDF')
    p.inputs['Base Color'].default_value=(*color,1)
    p.inputs['Metallic'].default_value=metallic;p.inputs['Roughness'].default_value=rough
    return m

def finish(o,name,mat,parent=None,loc=None):
    o.name=name
    if mat:o.data.materials.append(mat)
    if parent:o.parent=parent
    if loc is not None:o.location=loc
    return o

def bevel(o,amount,segments=4):
    mod=o.modifiers.new('Machined edge radius','BEVEL');mod.width=amount;mod.segments=max(segments,6);mod.harden_normals=True
    mod=o.modifiers.new('Surface normals','WEIGHTED_NORMAL');mod.keep_sharp=True;mod.weight=40

def cube(name,loc,dim,mat,parent=None,edge=.003):
    bpy.ops.mesh.primitive_cube_add()
    o=bpy.context.object;o.dimensions=dim
    bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
    if edge:bevel(o,edge)
    return finish(o,name,mat,parent,loc)

def cyl(name,loc,radius,depth,mat,parent=None,axis=(0,1,0),vertices=48,edge=.0007):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices,radius=radius,depth=depth)
    o=bpy.context.object;o.rotation_mode='QUATERNION'
    o.rotation_quaternion=Vector((0,0,1)).rotation_difference(Vector(axis).normalized())
    for p in o.data.polygons:p.use_smooth=len(p.vertices)==4
    if edge:bevel(o,edge,3)
    return finish(o,name,mat,parent,loc)

def sphere(name,loc,scale,mat,parent=None):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=40,ring_count=24)
    o=bpy.context.object;o.scale=scale
    for p in o.data.polygons:p.use_smooth=True
    return finish(o,name,mat,parent,loc)

def torus(name,loc,major,minor,mat,parent=None,axis=(0,1,0)):
    bpy.ops.mesh.primitive_torus_add(major_segments=64,minor_segments=12,major_radius=major,minor_radius=minor)
    o=bpy.context.object;o.rotation_mode='QUATERNION'
    o.rotation_quaternion=Vector((0,0,1)).rotation_difference(Vector(axis).normalized())
    for p in o.data.polygons:p.use_smooth=True
    return finish(o,name,mat,parent,loc)

def empty(name,loc,parent=None):
    o=bpy.data.objects.new(name,None);bpy.context.collection.objects.link(o)
    o.empty_display_type='ARROWS';o.empty_display_size=.015;o.rotation_mode='XYZ'
    if parent:o.parent=parent
    o.location=loc
    return o

def path(name,pts,radius,mat,parent=None):
    c=bpy.data.curves.new(name,'CURVE');c.dimensions='3D';c.resolution_u=2
    c.bevel_depth=radius;c.bevel_resolution=3
    s=c.splines.new('POLY');s.points.add(len(pts)-1)
    for p,co in zip(s.points,pts):p.co=(*co,1)
    o=bpy.data.objects.new(name,c);bpy.context.collection.objects.link(o)
    return finish(o,name,mat,parent)

def smooth_outline(pts,steps=6):
    r=[]
    for i in range(len(pts)):
        p0,p1,p2,p3=[Vector(pts[j%len(pts)]) for j in (i-1,i,i+1,i+2)]
        for k in range(steps):
            t=k/steps
            r.append(tuple(.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t*t*t)))
    return r

def plate(name,pts,y,depth,mat,parent,edge=.002):
    n=len(pts)
    verts=[(x,y-depth/2,z) for x,z in pts]+[(x,y+depth/2,z) for x,z in pts]
    # Normals corrected after creating closed caps and side walls.
    faces=[tuple(range(n-1,-1,-1)),tuple(range(n,n*2))]
    faces += [(i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n)]
    m=bpy.data.meshes.new(name);m.from_pydata(verts,[],faces);m.update()
    import bmesh
    bm=bmesh.new();bm.from_mesh(m);bmesh.ops.recalc_face_normals(bm,faces=list(bm.faces));bm.to_mesh(m);bm.free()
    o=bpy.data.objects.new(name,m);bpy.context.collection.objects.link(o)
    for p in m.polygons:p.use_smooth=True
    if edge:bevel(o,edge,4)
    return finish(o,name,mat,parent)

def curved_link(name,control,width,y,depth,mat,parent):
    controls=[Vector(x) for x in control];centers=[];tangent=[]
    for i in range(33):
        t=i/32;a,b,c,d=controls
        centers.append((1-t)**3*a+3*(1-t)**2*t*b+3*(1-t)*t*t*c+t**3*d)
        tangent.append((3*(1-t)**2*(b-a)+6*(1-t)*t*(c-b)+3*t*t*(d-c)).normalized())
    left=[];right=[]
    for i,(p,v) in enumerate(zip(centers,tangent)):
        w=width*(.78+.22*math.sin(math.pi*i/32))/2;n=Vector((-v.y,v.x))
        left.append(tuple(p+n*w));right.append(tuple(p-n*w))
    outline=left[:];p,v=centers[-1],tangent[-1];n=Vector((-v.y,v.x))
    for i in range(1,9):
        t=math.pi*i/8;outline.append(tuple(p+(n*math.cos(t)+v*math.sin(t))*width*.78/2))
    outline += list(reversed(right[:-1]));p,v=centers[0],tangent[0];n=Vector((-v.y,v.x))
    for i in range(1,8):
        t=math.pi*i/8;outline.append(tuple(p+(-n*math.cos(t)-v*math.sin(t))*width*.78/2))
    return plate(name,outline,y,depth,mat,parent,min(.002,depth*.22))

def descendants(root):return [root]+list(root.children_recursive)

def bounds(root,include_loop=True):
    bpy.context.view_layer.update();deps=bpy.context.evaluated_depsgraph_get();pts=[]
    for o in descendants(root):
        if o.type not in {'MESH','CURVE'}:continue
        if not include_loop and ('carry loop' in o.name or 'Loop socket' in o.name):continue
        ev=o.evaluated_get(deps)
        mesh=ev.to_mesh()
        pts.extend(ev.matrix_world@v.co for v in mesh.vertices)
        ev.to_mesh_clear()
    lo=Vector(tuple(min(p[i] for p in pts) for i in range(3)))
    hi=Vector(tuple(max(p[i] for p in pts) for i in range(3)))
    return lo,hi

