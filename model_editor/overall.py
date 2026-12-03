"""Whole-model uniform scale and positive, body-level mass redistribution."""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from measurements import reference_data,visible_size_mm
from servos import redistributed_masses

def numbers(element,key,default='0 0 0'):
    return np.fromstring(element.get(key,default),sep=' ')

def fmt(value):return ' '.join(f'{x:.16g}' for x in value)

def compile_trees(robot,scene):
    # Virtual assets also support exports to Unicode Windows directories.
    merged=deepcopy(robot)
    for child in scene:
        if child.tag!='include':merged.append(deepcopy(child))
    compiler=merged.find('compiler')
    if compiler is not None:compiler.attrib.pop('meshdir',None)
    assets={}
    for i,mesh in enumerate(merged.findall('asset/mesh')):
        file=Path(mesh.attrib['file'])
        if 'name' not in mesh.attrib:mesh.set('name',file.stem)
        name=f'mesh_{i}'+file.suffix
        assets[name]=file.read_bytes();mesh.set('file',name)
    return mujoco.MjModel.from_xml_string(ET.tostring(merged,encoding='unicode'),assets=assets)

def scale_robot(robot,scene,scale):
    for mesh in robot.findall('asset/mesh'):
        mesh.set('scale',fmt(numbers(mesh,'scale','1 1 1')*scale))
    for body in robot.findall('.//worldbody//body'):
        if 'pos' in body.attrib:body.set('pos',fmt(numbers(body,'pos')*scale))
        for child in body:
            if child.tag=='inertial':
                child.set('pos',fmt(numbers(child,'pos')*scale))
                child.set('mass',str(float(child.attrib['mass'])*scale**3))
                for key in ('fullinertia','diaginertia'):
                    if key in child.attrib:child.set(key,fmt(numbers(child,key)*scale**5))
            elif child.tag in ('geom','site','joint','camera'):
                for key in ('pos','fromto'):
                    if key in child.attrib:child.set(key,fmt(numbers(child,key)*scale))
                if child.tag in ('geom','site'):
                    if 'size' in child.attrib and child.get('type')!='mesh':
                        child.set('size',fmt(numbers(child,'size')*scale))
                    if 'mass' in child.attrib:child.set('mass',str(float(child.attrib['mass'])*scale**3))
    for key in scene.findall('keyframe/key'):
        if 'qpos' in key.attrib:
            q=numbers(key,'qpos');q[:3]*=scale;key.set('qpos',fmt(q))

def apply_overall(robot,scene,values,servos):
    scale=1.
    if values['overall_height_mm']:
        model=compile_trees(robot,scene)
        height=visible_size_mm(model,reference_data(model))[2]
        scale=values['overall_height_mm']/height
        scale_robot(robot,scene,scale)
    if values['overall_mass_g'] or servos:
        model=compile_trees(robot,scene)
        masses=redistributed_masses(model,values,servos,scale)
        for body in robot.findall('.//worldbody//body'):
            idx=model.body(body.get('name')).id
            if abs(masses[idx]-model.body_mass[idx])<1e-13:continue
            factor=masses[idx]/model.body_mass[idx]
            inertial=body.find('inertial')
            if inertial is None:
                inertial=ET.SubElement(body,'inertial')
            rotation=np.zeros(9);mujoco.mju_quat2Mat(rotation,model.body_iquat[idx])
            rotation=rotation.reshape(3,3)
            inertia=rotation@np.diag(model.body_inertia[idx]*factor)@rotation.T
            inertial.attrib.clear()
            inertial.set('pos',fmt(model.body_ipos[idx]))
            inertial.set('mass',str(masses[idx]))
            inertial.set('fullinertia',fmt([inertia[0,0],inertia[1,1],inertia[2,2],inertia[0,1],inertia[0,2],inertia[1,2]]))
    custom=robot.find('custom')
    if custom is None:custom=ET.SubElement(robot,'custom')
    ET.SubElement(custom,'numeric',name='editor_overall_scale',data=str(scale))
    return scale
