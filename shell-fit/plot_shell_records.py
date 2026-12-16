"""Plot stored inspection records; this does not rerun geometry or dynamics."""
from collections import Counter
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
names = ['baseline', 'proportional', 'wrapped']
reports = [json.loads((ROOT / 'evidence/historical-shell-reports' / (name + '.json')).read_text(encoding='utf8')) for name in names]
counts = [Counter(p['pair_type'] for pose in r['poses'] for p in pose['pairs'] if p['status'] == 'crossing') for r in reports]
robot = [c['robot-shell'] for c in counts]
shell = [c['shell-shell'] for c in counts]
fig, ax = plt.subplots(figsize=(8, 4.8), layout='constrained')
ax.bar(names, robot, width=.55, color='#527c9b', label='Robot / shell')
ax.bar(names, shell, bottom=robot, width=.55, color='#b86b42', label='Shell / shell')
for i, value in enumerate(a + b for a, b in zip(robot, shell)):
    ax.text(i, value + 45, f'{value:,}', ha='center', fontsize=11)
ax.set_ylim(0, 2800)
ax.set_ylabel('Crossing pair records across 22 poses\n(not unique physical collisions)')
ax.set_title('Stored shell inspection records', loc='left', fontweight='bold')
ax.spines[['top', 'right']].set_visible(False)
ax.legend(frameon=False)
ax.set_axisbelow(True)
ax.grid(axis='y', color='#dddddd', linewidth=.6)
fig.supxlabel('Different model signatures; all three reports retain crossing status.\nPlot generated from historical JSON, not a new geometry run.', fontsize=9)
fig.savefig(ROOT / 'figures/historical-crossing-records.png', dpi=150)
