from pathlib import Path
import sys,tkinter as tk
from PIL import Image
rootdir=Path(__file__).resolve().parents[2];sys.path.insert(0,str(rootdir/'model_editor'))
from editor import EditorApp
from model import load_editor_configuration
cfg=load_editor_configuration(rootdir/'shark_duck_plush_v2/assembly/shark-shell-wrapped.json')
root=tk.Tk();root.withdraw();app=EditorApp(root,'D:/Microduck',rootdir/'artifacts/shell-fit/capture-runtime',start_loop=False,initial_values=cfg[0],initial_colors=cfg[1],initial_parts=cfg[2],initial_servos=cfg[3],initial_grasp=cfg[4])
try:
 app.camera.azimuth=155;app.camera.elevation=-8;app.camera.distance=.78;app.camera.lookat[:]=[.005,0,.20]
 app.shell_panel.mode.set('实色');app.shell_panel.show_fur.set(True)
 Image.fromarray(app.render_frame()).save(rootdir/'artifacts/shell-fit/wrapped-solid.png')
 app.shell_panel.mode.set('实色');app.shell_panel.show_fur.set(False)
 Image.fromarray(app.render_frame()).save(rootdir/'artifacts/shell-fit/wrapped-no-fur.png')
 app.camera.azimuth=60
 Image.fromarray(app.render_frame()).save(rootdir/'artifacts/shell-fit/wrapped-no-fur-back.png')
 app.camera.azimuth=155
 app.shell_panel.mode.set('半透明');app.shell_panel.show_fur.set(False)
 Image.fromarray(app.render_frame()).save(rootdir/'artifacts/shell-fit/wrapped-transparent.png')
finally:app.close()
