from pathlib import Path
import sys,json,tkinter as tk
from PIL import Image,ImageGrab
rootdir=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(rootdir/'model_editor'))
from editor import EditorApp
from model import load_editor_configuration
cfg=load_editor_configuration(rootdir/'shark_duck_plush_v2/assembly/shark-shell-inspection.json')
report=json.loads((rootdir/'artifacts/shell-inspection/proportional-report.json').read_text(encoding='utf-8'))
root=tk.Tk();app=EditorApp(root,'D:/Microduck',rootdir/'artifacts/shell-inspection/capture-runtime',start_loop=False,
 initial_values=cfg[0],initial_colors=cfg[1],initial_parts=cfg[2],initial_servos=cfg[3],initial_grasp=cfg[4])
root.title('Microduck · 外壳与干涉检查')
root.update()
app.set_shell_report(report)
app.camera.azimuth=155;app.camera.elevation=-10;app.camera.distance=.60
app.camera.lookat[:]=[.015,0,.15]
def save(name):
 frame=app.render_frame();Image.fromarray(frame).save(rootdir/'artifacts/shell-inspection'/f'{name}.png')
 app._show_frame(frame);root.update()
save('interference-all')
ImageGrab.grab(window=int(root.frame(),0)).save(rootdir/'artifacts/shell-inspection/inspection-window.png')
for region,slug in [('头部','head'),('上半身','torso'),('腿部','legs')]:
 app.shell_panel.region.set(region);save('interference-'+slug)
app.shell_panel.region.set('全身');app.shell_action('live')
app.camera.azimuth=155;app.camera.elevation=-10;app.camera.distance=.60;app.camera.lookat[:]=[.015,0,.15]
save('transparent-shell')
app.shell_panel.enabled.set(False);save('robot-only')
app.close()
print('Screenshots captured')
