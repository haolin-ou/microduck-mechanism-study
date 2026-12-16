from pathlib import Path
import json,sys,tkinter as tk
project=Path('D:/Microduck')
sys.path.insert(0,str(project/'model_editor'))
from editor import EditorApp
from model import load_editor_configuration
folder=project/'model_editor/presets'
cfg=load_editor_configuration(folder/'shark-shell-inspection.json')
root=tk.Tk()
app=EditorApp(root,project,project/'model_editor/work-inspection',initial_values=cfg[0],initial_colors=cfg[1],initial_parts=cfg[2],initial_servos=cfg[3],initial_grasp=cfg[4])
root.title('Microduck · 外壳与干涉检查 · 27厘米候选')
report=folder/'shark-shell-inspection-report.json'
if report.is_file():
    try:app.set_shell_report(json.loads(report.read_text(encoding='utf-8')))
    except (ValueError,OSError) as exc:app.shell_panel.set_status('已打开模型；报告需重新检查：'+str(exc))
app.camera.azimuth=155;app.camera.elevation=-10;app.camera.distance=.60;app.camera.lookat[:]=[.015,0,.15]
root.mainloop()
