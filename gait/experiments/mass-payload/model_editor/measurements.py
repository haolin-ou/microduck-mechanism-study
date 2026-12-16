"""Visible robot bounds; environment and duplicate collision shapes are excluded."""
import numpy as np
import mujoco

def reference_data(model):
    data=mujoco.MjData(model)
    try:
        key=model.key('STAND').id
        data.qpos[:]=model.key_qpos[key]
        ids=model.actuator_trnid[:,0]
        adr=model.jnt_qposadr[ids]
        data.qpos[adr]=np.round(data.qpos[adr],4).astype(np.float32)
    except KeyError:
        pass
    mujoco.mj_forward(model,data)
    return data

def visible_size_mm(model,data):
    lows=[];highs=[]
    for g in range(model.ngeom):
        if model.geom_bodyid[g]==0 or model.geom_group[g]!=2 or model.geom_rgba[g,3]<=0:
            continue
        if model.body(int(model.geom_bodyid[g])).name in ('editor_grasp_object','editor_grasp_support_body'):continue
        rotation=data.geom_xmat[g].reshape(3,3)
        center=data.geom_xpos[g]
        size=model.geom_size[g]
        kind=model.geom_type[g]
        if kind==mujoco.mjtGeom.mjGEOM_MESH:
            mid=model.geom_dataid[g];start=model.mesh_vertadr[mid];count=model.mesh_vertnum[mid]
            vertices=model.mesh_vert[start:start+count].astype(float)@rotation.T+center
            low=vertices.min(0);high=vertices.max(0)
        else:
            if kind==mujoco.mjtGeom.mjGEOM_BOX:extent=np.abs(rotation)@size
            elif kind==mujoco.mjtGeom.mjGEOM_ELLIPSOID:extent=np.sqrt((rotation**2)@(size**2))
            elif kind==mujoco.mjtGeom.mjGEOM_SPHERE:extent=np.full(3,size[0])
            elif kind==mujoco.mjtGeom.mjGEOM_CAPSULE:extent=np.abs(rotation[:,2])*size[1]+size[0]
            elif kind==mujoco.mjtGeom.mjGEOM_CYLINDER:
                extent=np.abs(rotation[:,2])*size[1]+size[0]*np.sqrt(np.maximum(0,1-rotation[:,2]**2))
            else:raise ValueError('无法测量此可视几何体：'+str(kind))
            low=center-extent;high=center+extent
        lows.append(low);highs.append(high)
    if not lows:raise ValueError('模型没有可测量的外观。')
    return (np.max(highs,axis=0)-np.min(lows,axis=0))*1000
