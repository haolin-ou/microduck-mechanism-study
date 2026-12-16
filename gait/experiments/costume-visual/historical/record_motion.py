"""Record actual stepped MuJoCo states, never an authored motion animation."""
from pathlib import Path
import os, sys, contextlib, io, json
import numpy as np
import mujoco
from PIL import Image, ImageDraw
sys.dont_write_bytecode=True
sys.path.insert(0,'D:/Microduck')
from duck_sim import Simulation
HERE=Path(__file__).resolve().parent
ART=HERE/'artifacts';ART.mkdir(exist_ok=True)
previous=Path.cwd()
try:
 os.chdir(HERE/'model')
 with contextlib.redirect_stdout(io.StringIO()):sim=Simulation(scene=Path('scene.xml'),posture='tempo')
finally:os.chdir(previous)
for _ in range(100):sim.step()
options=mujoco.MjvOption();options.geomgroup[1]=0;options.geomgroup[3]=0;options.sitegroup[:]=0
camera=mujoco.MjvCamera();camera.type=mujoco.mjtCamera.mjCAMERA_FREE
camera.distance=.57;camera.azimuth=42;camera.elevation=-14
camera.lookat[:]=sim.data.qpos[:3];camera.lookat[2]+=.055
renderer=mujoco.Renderer(sim.model,height=720,width=720)
def frame(bare=False,hood=True,angle=42):
 options.geomgroup[1]=int(bare);options.geomgroup[4]=int(not bare);options.geomgroup[5]=int(not bare and hood)
 camera.azimuth=angle;camera.lookat[:]=sim.data.qpos[:3];camera.lookat[2]+=.055
 renderer.update_scene(sim.data,camera=camera,scene_option=options)
 return Image.fromarray(renderer.render().copy())
try:
 frame().save(ART/'standing.png')
 frame(hood=False).save(ART/'without-hood.png')
 frame(bare=True).save(ART/'original.png')
 combo=Image.new('RGB',(1440,720),'white');combo.paste(frame(),(0,0));combo.paste(frame(bare=True),(720,0));combo.save(ART/'costume-and-original.png')
 frames=[];states=[];start=float(sim.data.time);origin=sim.data.qpos[:3].copy();minup=1.
 for i in range(161):
  target=start+i/20
  while sim.data.time+1e-9<target:
   command=(.4,0,0) if sim.data.time-start<6 else (0,0,0)
   sim.step(command);minup=min(minup,sim.uprightness())
  img=frame().resize((600,600),Image.Resampling.LANCZOS)
  draw=ImageDraw.Draw(img);draw.rectangle((0,0,600,52),fill=(240,246,247))
  draw.text((14,10),'MICRODUCK | ACTUAL MUJOCO WALK',fill=(34,46,57))
  draw.text((14,30),f't={sim.data.time-start:4.2f}s  |  Visual outfit; original dynamics',fill=(59,70,80))
  frames.append(img)
  states.append({'time_s':float(sim.data.time-start),'position_m':sim.data.qpos[:3].tolist(),'uprightness':sim.uprightness(),'qpos':sim.data.qpos.tolist()})
  if i in (28,42,58):img.save(ART/f'walking-{i}.png')
 frames[0].save(ART/'walking.gif',save_all=True,append_images=frames[1:],duration=50,loop=0,optimize=False)
 (ART/'motion.json').write_text(json.dumps({'source':'actual MuJoCo integration using original ONNX/BAM controller','costume_physics':'visual-only, no added mass or contacts','duration_s':8,'walk_s':6,'stop_s':2,'displacement_m':(sim.data.qpos[:3]-origin).tolist(),'min_uprightness':minup,'final_xy_speed_m_s':float(np.linalg.norm(sim.data.qvel[:2])),'states':states},indent=2),encoding='utf-8')
 print(json.dumps({'frames':len(frames),'displacement_m':(sim.data.qpos[:3]-origin).tolist(),'min_uprightness':minup,'gif_bytes':(ART/'walking.gif').stat().st_size}))
finally:renderer.close()
