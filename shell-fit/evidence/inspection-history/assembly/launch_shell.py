from pathlib import Path
import sys,tkinter as tk
root_path=Path('D:/Microduck')
sys.path.insert(0,str(root_path/'model_editor'))
from editor import EditorApp
from model import load_editor_configuration
cfg=load_editor_configuration(Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).with_name('shark-shell.json'))
root=tk.Tk()
app=EditorApp(root,root_path,root_path/'model_editor/work',initial_values=cfg[0],initial_colors=cfg[1],initial_parts=cfg[2],initial_servos=cfg[3],initial_grasp=cfg[4])
root.title('Microduck · 鲨鱼鸭外壳装配版')
app.camera.distance=.80;app.camera.azimuth=155;app.camera.elevation=-9;app.camera.lookat[:]=[.02,0,.19]
root.mainloop()
