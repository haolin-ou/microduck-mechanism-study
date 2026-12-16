"""Render the actual reference-inspired shell from multiple angles and while walking."""
from pathlib import Path
import contextlib
import io
import sys
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from duck_sim import ROOT, Simulation

def main():
    with contextlib.redirect_stdout(io.StringIO()):
        sim=Simulation(scene=ROOT/"designs/penguin_shell/scene.xml",posture="tempo")
        for _ in range(100):sim.step()
    sim.model.vis.global_.offwidth=720
    sim.model.vis.global_.offheight=760
    camera=mujoco.MjvCamera();camera.type=mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance=.61;camera.elevation=-7
    option=mujoco.MjvOption();option.geomgroup[3]=0;option.sitegroup[:]=0
    font=ImageFont.truetype("C:/Windows/Fonts/arial.ttf",25)
    label_font=ImageFont.truetype("C:/Windows/Fonts/arial.ttf",18)
    with mujoco.Renderer(sim.model,height=720,width=640) as renderer:
        sheet=Image.new("RGB",(2560,810),"#f0f1f0")
        draw=ImageDraw.Draw(sheet)
        for i,(angle,label) in enumerate([(0,"FRONT"),(90,"SIDE"),(180,"BACK"),(35,"THREE QUARTER")]):
            camera.lookat[:]=sim.data.qpos[:3];camera.lookat[2]=.17
            camera.azimuth=angle
            renderer.update_scene(sim.data,camera=camera,scene_option=option)
            frame=Image.fromarray(renderer.render().copy())
            sheet.paste(frame,(i*640,50));draw.text((i*640+24,16),label,font=font,fill="#303439")
        draw.text((24,780),"PENGUIN SHELL / Microduck   |   Visual fit prototype - original dynamics",font=label_font,fill="#52575a")
        sheet.save(ROOT/"artifacts/penguin-shell-views.png")
        frames=[]
        with contextlib.redirect_stdout(io.StringIO()):
            for _ in range(200):sim.step((.4,0,0))
            for i in range(150):
                sim.step((.4,0,0));sim.step((.4,0,0))
                camera.lookat[:]=sim.data.qpos[:3];camera.lookat[2]+=.045
                camera.azimuth=35+np.rad2deg(sim.yaw());camera.elevation=-12
                renderer.update_scene(sim.data,camera=camera,scene_option=option)
                frame=Image.fromarray(renderer.render().copy())
                ImageDraw.Draw(frame).text((16,15),"CHICK WALK / PENGUIN SHELL",font=label_font,fill="#303439")
                frames.append(frame)
        frames[0].save(ROOT/"artifacts/penguin-shell-walk.gif",save_all=True,append_images=frames[1:],duration=40,loop=0)
    print(ROOT/"artifacts/penguin-shell-views.png")
    print(ROOT/"artifacts/penguin-shell-walk.gif")
if __name__=="__main__":main()
