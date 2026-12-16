from pathlib import Path
import sys,json,tkinter as tk
project=Path('D:/Microduck');sys.path.insert(0,str(project/'model_editor'))
log=(project/'model_editor/work-wrapped-launch.log').open('w',encoding='utf-8',buffering=1);sys.stdout=log;sys.stderr=log
from editor import EditorApp
from model import load_editor_configuration
folder=project/'model_editor/presets';cfg=load_editor_configuration(folder/'shark-shell-wrapped.json')
root=tk.Tk();app=EditorApp(root,project,project/'model_editor/work-wrapped',initial_values=cfg[0],initial_colors=cfg[1],initial_parts=cfg[2],initial_servos=cfg[3],initial_grasp=cfg[4])
root.title('Microduck · 分区放大包覆版 · 原型27.16cm / 外壳39.86cm')
app.set_shell_report(json.loads((folder/'shark-shell-wrapped-report.json').read_text(encoding='utf-8')))
app._leave_shell_preview();app.shell_panel.mode.set('实色');app.shell_panel.show_fur.set(True)
app.camera.azimuth=155;app.camera.elevation=-8;app.camera.distance=.78;app.camera.lookat[:]=[.005,0,.20]
app.shell_panel.set_status('分区包覆已载入；22姿态未见壳体穿入原型机。壳间接缝仍有干涉，可选报告姿态查看。')
print('WRAPPED_READY',len(app.session.parts),app.shell_dimensions.get(),flush=True)
root.mainloop()
