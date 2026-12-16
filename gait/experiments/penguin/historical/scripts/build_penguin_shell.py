"""Build the reference-inspired penguin visual shell; original dynamics stay intact."""
from pathlib import Path
import contextlib
import io
import json
import sys
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from duck_sim import ROOT, DEFAULT_SCENE, Simulation

OUTPUT = ROOT / "designs/penguin_shell"
HEAD_CENTER = np.array([.007, 0, .261])
HEAD_RADII = np.array([.065, .076, .067])
BODY_CENTER = np.array([-.004, 0, .121])
BODY_RADII = np.array([.077, .075, .092])

def vector(values):
    return " ".join(f"{value:.9g}" for value in values)

def ellipsoid(center, radii, subdivisions=4):
    mesh = trimesh.creation.icosphere(subdivisions=subdivisions)
    mesh.vertices = mesh.vertices * radii + center
    return mesh

def drill(center, direction, radius, length):
    transform = trimesh.geometry.align_vectors([0, 0, 1], direction)
    transform[:3, 3] = center
    return trimesh.creation.cylinder(radius=radius, height=length, sections=28,
                                    transform=transform)

def perforate(mesh, holes):
    return trimesh.boolean.difference([mesh, *holes], engine="manifold") if holes else mesh

def surface(phi, theta, center=BODY_CENTER, radii=BODY_RADII):
    return center + radii * np.array([np.sin(phi)*np.cos(theta),
                                     np.sin(phi)*np.sin(theta), np.cos(phi)])

def ribbon(phi_bounds, theta_bounds, thickness=.003, steps=(70, 12)):
    """Closed elliptical ribbon with genuinely open areas between adjacent ribs."""
    count_phi, count_theta = steps
    vertices = []
    for offset in (0, -thickness):
        for phi in np.linspace(*phi_bounds, count_phi):
            for theta in np.linspace(*theta_bounds, count_theta):
                vertices.append(surface(phi, theta, radii=BODY_RADII+offset))
    faces = []
    layer = count_phi*count_theta
    for i in range(count_phi-1):
        for j in range(count_theta-1):
            a=i*count_theta+j; b=a+count_theta
            faces.extend([(a,b,b+1),(a,b+1,a+1),
                          (a+layer,b+1+layer,b+layer),(a+layer,a+1+layer,b+1+layer)])
    boundary = (list(range(count_theta))
                + [i*count_theta+count_theta-1 for i in range(1,count_phi)]
                + list(range(layer-2,layer-count_theta-1,-1))
                + [i*count_theta for i in range(count_phi-2,0,-1)])
    for a,b in zip(boundary,boundary[1:]+boundary[:1]):
        faces.extend([(a,a+layer,b+layer),(a,b+layer,b)])
    mesh=trimesh.Trimesh(vertices,faces,process=True)
    mesh.fix_normals()
    return mesh

def face_patch(side):
    """Conformal raised ivory patch, broad cheek and narrower rounded brow."""
    rings, count = 18, 100
    vertices=[]
    for depth in (.0022, .005):
        for radius in np.linspace(.001,1,rings):
            for theta in np.linspace(0,2*np.pi,count,endpoint=False):
                z=.255 + .046*radius*np.sin(theta)
                y=side*.027 + .031*radius*np.cos(theta)*(1-.19*radius*np.sin(theta))
                normalized=(y/HEAD_RADII[1])**2+((z-HEAD_CENTER[2])/HEAD_RADII[2])**2
                x=HEAD_CENTER[0]+HEAD_RADII[0]*np.sqrt(max(.001,1-normalized))+depth
                vertices.append([x,y,z])
    faces=[]; layer=rings*count
    for r in range(rings-1):
        for j in range(count):
            a=r*count+j;b=r*count+(j+1)%count;c=a+count;d=b+count
            faces.extend([(a,b,d),(a,d,c),(a+layer,d+layer,b+layer),(a+layer,c+layer,d+layer)])
    for r in (0,rings-1):
        for j in range(count):
            a=r*count+j;b=r*count+(j+1)%count
            faces.extend([(a,a+layer,b+layer),(a,b+layer,b)])
    mesh=trimesh.Trimesh(vertices,faces,process=True);mesh.fix_normals()
    return mesh

def build():
    OUTPUT.mkdir(parents=True,exist_ok=True)
    meshes=OUTPUT/"meshes";meshes.mkdir(exist_ok=True)
    with contextlib.redirect_stdout(io.StringIO()):
        original=Simulation(posture="tempo")
    robot=ET.parse(DEFAULT_SCENE.parent/"robot_groundcontact.xml").getroot()
    scene=ET.parse(DEFAULT_SCENE).getroot()
    compiler=robot.find("compiler")
    compiler.set("meshdir",str((DEFAULT_SCENE.parent/"assets").resolve()))
    asset=robot.find("asset")
    # Absolute original resources let this variant live outside the vendor folder.
    for entry in asset:
        if "file" in entry.attrib:
            entry.set("file",str((DEFAULT_SCENE.parent/"assets"/entry.get("file")).resolve()))
    colors={
        "charcoal":(".047 .051 .055 1", ".22", ".35"),
        "ivory":(".90 .895 .865 1", ".16", ".3"),
        "eyes":(".006 .008 .011 1", ".75", ".9"),
        "glint":(".98 .99 1 1", ".6", ".8"),
        "fastener":(".09 .095 .10 1", ".45", ".6"),
        "seam":(".012 .014 .017 1", ".08", ".2"),
    }
    for name,(rgba,specular,shininess) in colors.items():
        ET.SubElement(asset,"material",name="penguin_"+name,rgba=rgba,
                      specular=specular,shininess=shininess)
    # Remove the rectangular visual head, retaining internal mechanics and every collision.
    head_visual={"lens","face_part","jaw_soft","top_head_shell","bottom_head_shell",
                 "soft_mouth_top","noenoeil","jaw","m12_lens_holder","motor_support"}
    foot_visual={"foot_left","foot_right","ankle_left","ankle_right","sole_left","sole_right"}
    for geom in robot.findall(".//worldbody//geom"):
        if geom.get("class")!="visual":continue
        name=geom.get("mesh")
        if name in head_visual:
            geom.set("rgba","0 0 0 0")
        elif name in foot_visual:
            geom.set("material","penguin_charcoal");geom.attrib.pop("rgba",None)
    parts=[]
    def add(name,mesh,material,body="trunk_base"):
        if mesh.is_empty or not np.isfinite(mesh.vertices).all():
            raise ValueError("Invalid shell geometry: "+name)
        body_id=original.model.body(body).id
        position=original.data.xpos[body_id]
        rotation=original.data.xmat[body_id].reshape(3,3)
        local=mesh.copy()
        local.vertices=(local.vertices-position)@rotation
        path=meshes/(name+".obj");local.export(path)
        mesh_name="penguin_"+name
        ET.SubElement(asset,"mesh",name=mesh_name,file=str(path),smoothnormal="true")
        target=robot.find(f".//body[@name='{body}']")
        ET.SubElement(target,"geom",name=mesh_name,type="mesh",mesh=mesh_name,
                      material="penguin_"+material,group="2",contype="0",conaffinity="0",density="0")
        parts.append({"name":name,"body":body,"bounds_world_m":mesh.bounds.tolist(),
                      "vertices":len(mesh.vertices),"faces":len(mesh.faces),
                      "watertight":bool(mesh.is_watertight)})
    head=perforate(ellipsoid(HEAD_CENTER,HEAD_RADII),
                   [ellipsoid(HEAD_CENTER,HEAD_RADII-.003),
                    drill(HEAD_CENTER+[0,0,-.065],[0,0,1],.024,.030)])
    holes=[]
    # Face remains uninterrupted. Symmetric holes occupy side/back/crown.
    for phi_deg,theta_deg,radius in [
        (42,65,.003),(55,81,.004),(75,81,.006),(99,86,.004),(123,82,.003),
        (35,110,.004),(61,116,.007),(88,117,.004),(115,119,.006),
        (49,149,.004),(80,151,.009),(111,151,.004),(133,140,.003),
        (24,145,.003),(145,103,.0028)]:
        for sign in (-1,1):
            phi,theta=np.deg2rad([phi_deg,sign*theta_deg])
            normal=np.array([np.sin(phi)*np.cos(theta),np.sin(phi)*np.sin(theta),np.cos(phi)])
            location=HEAD_CENTER+HEAD_RADII*normal
            holes.append(drill(location,normal,radius,.016))
    add("head_shell",perforate(head,holes),"charcoal","jaw_soft")
    for side,label in ((1,"left"),(-1,"right")):
        add("face_"+label,face_patch(side),"ivory","jaw_soft")
        y=side*.030;z=.269
        x=HEAD_CENTER[0]+HEAD_RADII[0]*np.sqrt(1-(y/HEAD_RADII[1])**2-((z-HEAD_CENTER[2])/HEAD_RADII[2])**2)
        add("eye_"+label,ellipsoid([x+.007,y,z],[.0075,.008,.010]),"eyes","jaw_soft")
        add("eye_glint_"+label,ellipsoid([x+.0132,y-.0018,z+.0035],[.0018,.002,.0022],2),"glint","jaw_soft")
    add("beak_upper",ellipsoid([.074,0,.246],[.021,.016,.012]),"charcoal","jaw_soft")
    add("beak_lower",ellipsoid([.070,0,.240],[.017,.013,.0045]),"seam","jaw_soft")
    for side,label in ((1,"left"),(-1,"right")):
        angle=side*np.deg2rad(44)
        add("front_ribbon_"+label,ribbon(np.deg2rad([20,156]),[angle-.12,angle+.12]),
            "ivory")
        for i,phi in enumerate(np.deg2rad([36,74,115,145])):
            center=surface(phi,angle)
            normal=(center-BODY_CENTER)/BODY_RADII
            bolt=drill(center+normal*.0013,normal,.0034,.0014)
            add(f"front_bolt_{label}_{i}",bolt,"fastener")
            add(f"front_bolt_center_{label}_{i}",drill(center+normal*.0021,normal,.00125,.0005),"seam")
    for i,phi_deg in enumerate((57,96,137)):
        phi=np.deg2rad(phi_deg)
        add(f"belly_band_{i}",ribbon([phi-.057,phi+.057],np.deg2rad([-86,86]),steps=(12,90)),"ivory")
    for side,label in ((1,"left"),(-1,"right")):
        for index,theta_deg in enumerate((103,145)):
            theta=side*np.deg2rad(theta_deg)
            rib=ribbon(np.deg2rad([20,156]),[theta-.14,theta+.14])
            cutters=[]
            for i,phi_deg in enumerate((39,62,85,108,132)):
                center=surface(np.deg2rad(phi_deg),theta)
                normal=(center-BODY_CENTER)/BODY_RADII
                cutters.append(drill(center,normal,.0048 if i%2 else .003,.018))
            add(f"back_rib_{label}_{index}",perforate(rib,cutters),"charcoal")
        # Static flipper aligned down and out from the shoulder, moving with torso.
        wing_center=np.array([.001,side*.094,.159])
        transform=trimesh.transformations.rotation_matrix(side*np.deg2rad(23),[1,0,0])
        wing=ellipsoid([0,0,0],[.026,.0055,.056])
        wing.apply_transform(transform);wing.apply_translation(wing_center)
        cutters=[]
        normal=transform[:3,:3]@np.array([0,1,0])
        for x,z,radius in [(0,.030,.004),(-.009,.011,.0035),(.009,.003,.006),
                            (-.008,-.018,.005),(.006,-.033,.003),(0,-.045,.0025)]:
            center=wing_center+transform[:3,:3]@np.array([x,0,z])
            cutters.append(drill(center,normal,radius,.025))
        add("flipper_"+label,perforate(wing,cutters),"charcoal")
        pivot=np.array([.001,side*.074,.207])
        add("flipper_pivot_"+label,drill(pivot,[0,side,0],.007,.013),"fastener")
    # Keep the existing rear battery and support unobstructed between the ribs.
    ET.indent(robot)
    ET.ElementTree(robot).write(OUTPUT/"robot.xml",encoding="utf-8",xml_declaration=True)
    scene.find("include").set("file","robot.xml")
    # Neutral studio floor for clear silhouette; contact settings remain unchanged.
    ground=scene.find(".//material[@name='groundplane']")
    ground.attrib.pop("texture",None);ground.set("rgba",".84 .845 .83 1");ground.set("reflectance",".05")
    sky=scene.find(".//texture[@type='skybox']")
    sky.set("rgb1",".93 .94 .94");sky.set("rgb2",".93 .94 .94")
    scene.find("visual/rgba").set("haze",".93 .94 .94 1")
    ET.SubElement(scene.find("worldbody"),"light",name="shell_fill",pos="1 -2 2",
                  dir="-1 2 -2",diffuse=".35 .35 .35",castshadow="false")
    ET.indent(scene)
    ET.ElementTree(scene).write(OUTPUT/"scene.xml",encoding="utf-8",xml_declaration=True)
    (OUTPUT/"parts.json").write_text(json.dumps({"mode":"visual-only; no added mass or collisions",
         "head_dimensions_m":(HEAD_RADII*2).tolist(),"body_dimensions_m":(BODY_RADII*2).tolist(),
         "parts":parts},indent=2)+"\n",encoding="utf-8")
    print(f"Built {len(parts)} parts: {OUTPUT/'scene.xml'}")

if __name__=="__main__":
    build()
