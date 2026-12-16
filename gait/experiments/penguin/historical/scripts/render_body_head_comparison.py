"""Render old/new physical motion at the same real-time playback speed."""
from pathlib import Path
import contextlib
import io
import sys
import shutil
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from duck_sim import Simulation
from duck_tempo import WalkingTempo

def main():
    sims=[]
    with contextlib.redirect_stdout(io.StringIO()):
        for old in (True,False):
            sim=Simulation(scene=ROOT/"designs/penguin_shell/scene.xml",posture="tempo")
            if old:
                sim.tempo=WalkingTempo(ROOT/"poses/tempo-before-body-head.json")
                sim.reset()
            for _ in range(100):sim.step()
            for _ in range(200):sim.step((.4,0,0))
            sims.append(sim)
    camera=mujoco.MjvCamera()
    camera.type=mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance=.50;camera.elevation=-7
    option=mujoco.MjvOption();option.geomgroup[3]=0;option.sitegroup[:]=0
    font=ImageFont.truetype("C:/Windows/Fonts/msyh.ttc",23)
    small=ImageFont.truetype("C:/Windows/Fonts/msyh.ttc",16)
    renderers=[mujoco.Renderer(sim.model,height=400,width=500) for sim in sims]
    frames=[]
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            for tick in range(100):
                for sim in sims:
                    sim.step((.4,0,0));sim.step((.4,0,0))
                sheet=Image.new("RGB",(1000,880),"#f1f2f1")
                draw=ImageDraw.Draw(sheet)
                for col,(sim,renderer) in enumerate(zip(sims,renderers)):
                    draw.text((col*500+20,10),"修改前" if col==0 else "修改后 · 身体前倾，头部更稳",font=font,fill="#20272b")
                    for row,azimuth in enumerate((180,90)):
                        camera.lookat[:]=sim.data.qpos[:3];camera.lookat[2]+=.048
                        camera.azimuth=azimuth+np.rad2deg(sim.yaw())
                        renderer.update_scene(sim.data,camera=camera,scene_option=option)
                        sheet.paste(Image.fromarray(renderer.render().copy()),(col*500,45+row*400))
                draw.text((20,853),"正面 / 侧面    同一物理模型 · 正常播放速度 · 仅调整控制",font=small,fill="#454d51")
                frames.append(sheet)
        target=ROOT/"artifacts/body-head-comparison.gif"
        frames[0].save(target,save_all=True,append_images=frames[1:],duration=40,loop=0)
        frames[35].save(ROOT/"artifacts/body-head-comparison.png")
        print(target)
    finally:
        for renderer in renderers:renderer.close()

if __name__=="__main__":main()
