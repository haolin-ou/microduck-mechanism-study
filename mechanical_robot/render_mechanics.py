"""Evidence pictures from actual MuJoCo bodies, plus measured axis dimensions."""
from pathlib import Path
import json
import mujoco,numpy as np
from PIL import Image,ImageDraw,ImageFont
from runtime import MechanicalSimulation,ORIGINAL_SCENE,DESIGN

OUT=DESIGN/'artifacts'
FONT=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',22)
SMALL=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',18)
BIG=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',30)

def source_model():
    model=mujoco.MjModel.from_xml_path(str(ORIGINAL_SCENE));data=mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model,data,model.key('STAND').id);data.qpos[2]=.1172;mujoco.mj_forward(model,data)
    old_covers={'top_head_shell','bottom_head_shell','face_part','lens','noenoeil','jaw','jaw_soft','m12_lens_holder','soft_mouth_top','left_shell','right_shell','foot_left','foot_right','sole_left','sole_right'}
    for gid in range(model.ngeom):
        if model.geom_type[gid]==mujoco.mjtGeom.mjGEOM_MESH and model.mesh(int(model.geom_dataid[gid])).name in old_covers:model.geom_group[gid]=1
    return model,data

def panel(model,data,bare=False,angle=145):
    model.vis.global_.offwidth=700;model.vis.global_.offheight=760
    option=mujoco.MjvOption();option.geomgroup[3]=0;option.sitegroup[:]=0
    if bare:option.geomgroup[1]=0
    camera=mujoco.MjvCamera();camera.azimuth=angle;camera.elevation=-12;camera.distance=.64;camera.lookat[:]=[0,0,.145]
    with mujoco.Renderer(model,height=650,width=600) as renderer:
        renderer.update_scene(data,camera=camera,scene_option=option)
        return Image.fromarray(renderer.render())

def comparisons():
    OUT.mkdir(parents=True,exist_ok=True);sim=MechanicalSimulation();old,olddata=source_model()
    sheet=Image.new('RGB',(1800,900),'#f0f3f7');draw=ImageDraw.Draw(sheet)
    entries=[(old,olddata,True,'原版承力机构'),(sim.model,sim.data,True,'第二版：新轴距与支架'),(sim.model,sim.data,False,'第二版：装上外壳')]
    for i,(model,data,bare,title) in enumerate(entries):
        sheet.paste(panel(model,data,bare),(600*i,64));draw.text((600*i+25,20),title,font=BIG,fill='#26394e')
    changes=sim.layout;cfg=json.loads(Path(__file__).with_name('config.json').read_text(encoding='utf-8-sig'))
    rows=['同一比例显示 · 静态机械布置图，不代表动态动作通过',
          f"大腿轴距 42 → {cfg['thigh_axis_distance_mm']} mm    小腿轴距 42 → {cfg['shin_axis_distance_mm']} mm    双颈轴距 50 → {cfg['neck_axis_distance_mm']} mm",
          '髋 yaw 基距 35 → 44 mm    电池横置新托盘    双侧承力板 / 短颈叉架',
          f'原硬件尺寸保留 · {sim.model.nu} 个主动关节 · 新版估计质量 {sim.model.body_mass.sum()*1000:.1f} g']
    for row,text in enumerate(rows):draw.text((28,735+38*row),text,font=FONT,fill='#26394e')
    sheet.save(OUT/'mechanical-comparison.png')
    folded=sim.motion_config.get('fold_targets_by_name')
    if folded:
        sim.data.qpos[sim.policy.joint_qpos_indices]=[folded[name] for name in sim.joint_names];mujoco.mj_forward(sim.model,sim.data)
        image=panel(sim.model,sim.data,True,90);draw=ImageDraw.Draw(image);draw.rectangle((0,0,600,55),fill='#f0f3f7');draw.text((15,12),'固定机身运动学姿态 · 非动力学验证',font=SMALL,fill='#26394e');image.save(OUT/'fold-kinematics.png')
    print(str(OUT/'mechanical-comparison.png'))

if __name__=='__main__':comparisons()
