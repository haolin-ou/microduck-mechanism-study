from pathlib import Path
import json
from runtime import MechanicalSimulation,DESIGN
from verify_motion import roll_case

def main():
 s=MechanicalSimulation();rows=[]
 for duration in [1.5,2.,2.5,3.,3.5,4.,5.]:
  m,_=roll_case(s,duration);rows.append(m)
  print(json.dumps({k:m.get(k) for k in ['behavior_duration_s','passed','net_forward_rotation_rad','body_pitch_integral_rad','final_2s_minimum_uprightness','max_motor_torque_Nm','checks']}),flush=True)
 (DESIGN/'artifacts/roll_duration_trials.json').write_text(json.dumps(rows,indent=2))
if __name__=='__main__':main()
