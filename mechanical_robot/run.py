"""Launch the reference robot without touching the previous designs."""
import argparse
from pathlib import Path
import traceback
from runtime import ReferenceSimulation
from viewer import run

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--scene',type=Path,default=Path('D:/Microduck/designs/mechanical_robot/scene.xml'))
    parser.add_argument('--frames',type=int)
    parser.add_argument('--screenshot',type=Path)
    parser.add_argument('--roll-duration',type=float,default=3.)
    args=parser.parse_args()
    try:
        sim=ReferenceSimulation(scene=args.scene,roll_duration=args.roll_duration,heading_hold=True)
        for _ in range(round(2/sim.control_dt)):sim.step()
        run(sim,max_frames=args.frames,screenshot=args.screenshot)
    except Exception:
        log=Path('D:/Microduck/designs/mechanical_robot/artifacts/last-error.txt');log.parent.mkdir(parents=True,exist_ok=True);log.write_text(traceback.format_exc(),encoding='utf-8')
        raise
