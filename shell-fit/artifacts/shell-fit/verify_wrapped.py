from pathlib import Path
import sys,json
P=Path(__file__).parent;root=P.parents[1];sys.path.insert(0,str(root/'model_editor'))
from model import load_editor_configuration
from runtime import EditorSession
from shell_inspection import run_check
cfg=load_editor_configuration(root/'shark_duck_plush_v2/assembly/shark-shell-wrapped.json')
session=EditorSession(Path('D:/Microduck'),P/'verify-runtime')
try:
 sim=session.apply(cfg[0],colors=cfg[1],parts=cfg[2],servos=cfg[3],grasp=cfg[4]);qpos=sim.data.qpos.copy()
finally:session.close()
r=run_check(Path('D:/Microduck'),P/'verification',cfg[0],cfg[1],cfg[2],cfg[3],cfg[4],qpos,scan=True)
r['warnings'].extend(['本版优先保留真实包覆，护领/腿套与主壳接缝仍有局部穿插，尚未设计柔性连接。','旧步态下放大脚套可入地约10.8毫米；站姿脚底不入地。','外壳仅为零质量可视几何，尚未计入材料重量，也未改变控制器接触模型。'])
(P/'wrapped-report.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(r['summary'],ensure_ascii=False),flush=True)
