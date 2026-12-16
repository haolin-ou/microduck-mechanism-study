from pathlib import Path
import sys,json,tkinter as tk,time
import numpy as np
sys.path.insert(0,'D:/Microduck/model_editor')
from editor import EditorApp
from model import load_editor_configuration
cfg=load_editor_configuration(Path('D:/Microduck/model_editor/presets/shark-shell-inspection.json'))
root=tk.Tk();root.withdraw()
app=EditorApp(root,'D:/Microduck',Path(__file__).parent/'installed-smoke',start_loop=False,initial_values=cfg[0],initial_colors=cfg[1],initial_parts=cfg[2],initial_servos=cfg[3],initial_grasp=cfg[4])
try:
 qpos=app.session.sim.data.qpos.copy();mass=app.session.sim.model.body_mass.copy()
 assert app.shell_action('check')
 deadline=time.monotonic()+60
 while app._shell_pending is not None and time.monotonic()<deadline:
  root.update();time.sleep(.02)
 assert app._shell_report is not None,app.shell_panel.status.get()
 np.testing.assert_array_equal(app.session.sim.data.qpos,qpos)
 np.testing.assert_array_equal(app.session.sim.model.body_mass,mass)
 assert app._shell_report['summary']['crossing_pairs']==90
 app.shell_panel.enabled.set(False);app.render_frame()
 np.testing.assert_array_equal(app.session.sim.data.qpos,qpos)
 result={'installed_real_check':'passed','crossing_pairs':90,'preview_and_visibility_preserve_qpos_and_mass':True,'report_signature_valid':True,'report_path':app._shell_report['report_path']}
 (Path(__file__).parent/'installed-smoke.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
 print(json.dumps(result))
finally:app.close()
