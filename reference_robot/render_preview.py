"""Actual MuJoCo geometry and dynamic movement previews; no animated root poses."""
from pathlib import Path
import argparse
import numpy as np
import mujoco
from PIL import Image,ImageDraw,ImageFont
from runtime import ReferenceSimulation

OUT=Path('D:/Microduck/designs/reference_robot/artifacts')
FONT=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',20)
BIG=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',29)

def setup(sim,width=600,height=700):
    sim.model.vis.global_.offwidth=max(1200,width);sim.model.vis.global_.offheight=max(1000,height)
    camera=mujoco.MjvCamera();camera.type=mujoco.mjtCamera.mjCAMERA_FREE;camera.distance=.60;camera.elevation=-10;camera.lookat[:]=[0,0,.155]
    option=mujoco.MjvOption();option.geomgroup[3]=0;option.sitegroup[:]=0
    return camera,option,mujoco.Renderer(sim.model,height=height,width=width)

def views(scene):
    sim=ReferenceSimulation(scene=scene,roll_duration=3.,heading_hold=True)
    for _ in range(100):sim.step()
    camera,option,renderer=setup(sim)
    sheet=Image.new('RGB',(1800,800),'#eef1f5');draw=ImageDraw.Draw(sheet)
    with renderer:
        for i,(angle,label) in enumerate([(145,'THREE QUARTER'),(180,'FRONT'),(90,'SIDE')]):
            camera.azimuth=angle;camera.lookat[:]=[sim.data.qpos[0],sim.data.qpos[1],.155]
            renderer.update_scene(sim.data,camera=camera,scene_option=option);sheet.paste(Image.fromarray(renderer.render()),(i*600,55))
            draw.text((i*600+22,17),label,font=FONT,fill='#324154')
    draw.text((24,764),f'ORIGINAL HARDWARE / NEW PHYSICAL STRUCTURE    Mass: {sim.model.body_mass.sum()*1000:.0f} g   |   CAD density estimate / experimental structure',font=FONT,fill='#324154')
    sheet.save(OUT/'structure-views.png')

def motion(scene,kind):
    sim=ReferenceSimulation(scene=scene,roll_duration=3.,heading_hold=True)
    for _ in range(100):sim.step()
    camera,option,renderer=setup(sim,560,640);camera.azimuth=125;camera.distance=.68
    if kind=='roll':sim.trigger_roll()
    elif kind=='fold':sim.toggle_fold()
    frames=[];duration=8 if kind!='walk' else 7
    with renderer:
        for step in range(int(duration/.04)):
            command=(.4,0,0) if kind=='walk' and step<125 else (0,0,0)
            if kind=='fold' and step==100:sim.toggle_fold()
            sim.step(command);sim.step(command)
            camera.lookat[:]=[sim.data.qpos[0],sim.data.qpos[1],max(.12,sim.data.qpos[2]+.035)]
            renderer.update_scene(sim.data,camera=camera,scene_option=option)
            frame=Image.fromarray(renderer.render());draw=ImageDraw.Draw(frame)
            draw.rectangle((0,0,560,65),fill='#eef1f5')
            draw.text((15,8),f'{kind.upper()} / PHYSICS TRIAL',font=BIG,fill='#26374c')
            draw.text((15,40),f't={sim.data.time-2:.2f}s   {sim.mode.upper()}   upright={sim.uprightness():.2f}',font=FONT,fill='#435167')
            frames.append(frame)
    frames[0].save(OUT/f'{kind}-trial.gif',save_all=True,append_images=frames[1:],duration=40,loop=0,optimize=False)
    frames[len(frames)//2].save(OUT/f'{kind}-trial.png')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--scene',type=Path,default=Path('D:/Microduck/designs/reference_robot/scene.xml'));parser.add_argument('--only',choices=['views','walk','fold','roll','all'],default='all')
    args=parser.parse_args();OUT.mkdir(parents=True,exist_ok=True)
    if args.only in ('all','views'):views(args.scene)
    for kind in ('walk','fold','roll'):
        if args.only in ('all',kind):motion(args.scene,kind)
    print(str(OUT))
