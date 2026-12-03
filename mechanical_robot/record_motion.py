"""Record real free-root simulation, with no edited poses between frames."""
from pathlib import Path
import json
import mujoco,numpy as np
from PIL import Image,ImageDraw,ImageFont
from runtime import MechanicalSimulation,DESIGN
FONT=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',20)
SMALL=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',16)
def record():
 s=MechanicalSimulation();out=DESIGN/'artifacts';out.mkdir(parents=True,exist_ok=True)
 s.model.vis.global_.offwidth=720;s.model.vis.global_.offheight=720
 option=mujoco.MjvOption();option.geomgroup[3]=0;option.sitegroup[:]=0
 camera=mujoco.MjvCamera();camera.azimuth=130;camera.elevation=-12;camera.distance=.57;camera.lookat[:]=[0,0,.14]
 for _ in range(100):s.step()
 frames=[];poses=[];snapshot=None
 with mujoco.Renderer(s.model,width=720,height=720) as renderer:
  for i in range(100):
   if i==10:s.toggle_fold()
   if i==55:s.toggle_fold()
   for _ in range(5):s.step()
   renderer.update_scene(s.data,camera=camera,scene_option=option);im=Image.fromarray(renderer.render());draw=ImageDraw.Draw(im)
   draw.rectangle((0,0,720,70),fill='#f0f3f7');draw.text((18,8),'第二版机械机构 · 实际动力学收拢 / 起立',font=FONT,fill='#26394e')
   draw.text((18,39),f'{s.mode}   t={s.data.time:.1f}s   机身竖直度={s.uprightness():.3f}',font=SMALL,fill='#26394e')
   draw.rectangle((0,673,720,720),fill='#f0f3f7');draw.text((18,685),'原硬件尺寸 · 电机驱动自由机身 · 实验模型，尚非加工图',font=SMALL,fill='#26394e')
   frames.append(im);poses.append({'time':float(s.data.time),'mode':s.mode,'qpos':s.data.qpos.tolist(),'up':s.uprightness()})
   if i==50:snapshot=im.copy();snapshot.save(out/'fold-dynamic.png')
 frames[0].save(out/'fold-unfold.gif',save_all=True,append_images=frames[1:],duration=100,loop=0,optimize=True)
 (out/'fold_recording_poses.json').write_text(json.dumps(poses),encoding='utf-8')
 print(out/'fold-unfold.gif')
if __name__=='__main__':record()
