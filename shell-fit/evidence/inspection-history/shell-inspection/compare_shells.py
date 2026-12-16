from pathlib import Path
import sys,json,contextlib,io
import numpy as np
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'model_editor'))
from model import load_editor_configuration,save_preset
from runtime import EditorSession
from shell_geometry import decorate_parts,scale_parts,shell_geom_info,bounds_for_geoms
from shell_inspection import geometry_map,run_check,format_report
base=root/'shark_duck_plush_v2/assembly'
out=root/'artifacts/shell-inspection'
values,colors,parts,servos,grasp=load_editor_configuration(base/'shark-shell.json')
session=EditorSession(Path('D:/Microduck'),out/'measurement-runtime')
try:
 sim=session.apply(values,colors=colors,parts=parts,servos=servos,grasp=grasp)
 tagged=decorate_parts(parts,sim.model,sim.data)
 info=geometry_map(sim.model,tagged)
 sizes={}
 for kind in ('robot','shell'):
  low,high=bounds_for_geoms(sim.model,sim.data,[g for g,i in info.items() if i['kind']==kind])
  sizes[kind]=((high-low)*1000).tolist()
 factor=100*sizes['robot'][2]/sizes['shell'][2]
 save_preset(base/'shark-shell-reference.json',values,colors,tagged,servos,grasp)
 candidate=scale_parts(tagged,global_scale=factor)
 save_preset(base/'shark-shell-inspection.json',values,colors,candidate,servos,grasp)
 originalqpos=sim.data.qpos.copy()
 print(json.dumps({'reference_size_mm':sizes,'proportional_scale_percent':factor},ensure_ascii=False),flush=True)
 baseline=run_check('D:/Microduck',out,values,colors,tagged,servos,grasp,originalqpos,scan=False)
 (out/'reference-report.json').write_text(json.dumps(baseline,ensure_ascii=False,indent=2),encoding='utf-8')
 print('REFERENCE REPORT',format_report(baseline),flush=True)
 result=run_check('D:/Microduck',out,values,colors,candidate,servos,grasp,originalqpos,scan=True)
 (out/'proportional-report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
 (out/'comparison.json').write_text(json.dumps(dict(reference_size_mm=sizes,proportional_scale_percent=factor,reference_summary=baseline['summary'],proportional_summary=result['summary'],proportional_dimensions=result['dimensions']),ensure_ascii=False,indent=2),encoding='utf-8')
 print('PROPORTIONAL REPORT',format_report(result),flush=True)
finally:session.close()
