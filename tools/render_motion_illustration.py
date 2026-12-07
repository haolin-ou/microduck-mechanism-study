"""Create a schematic animation, NOT a physics rollout or policy replay.

Run with Python, numpy, matplotlib and Pillow. Geometry, timing and leg
motion are authored for explanation; only the payload value and COM offset
example are taken from the archived project. No upstream mesh is used.
"""
from pathlib import Path
import json
import io
import hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]


def main():
    preset_path = ROOT/'model_editor/presets/mouth-grasp-demo.json'
    test_path = ROOT/'model_editor/test_model.py'
    mass = json.loads(preset_path.read_text(encoding='utf-8'))['grasp']['mass_g']
    assert 'torso_com_x_mm=5, torso_com_z_mm=-4' in test_path.read_text(encoding='utf-8')
    frames = []
    for frame in range(48):
        phase = 2*np.pi*frame/24
        fig, axes = plt.subplots(1, 3, figsize=(9, 4.5), dpi=100)
        fig.subplots_adjust(left=.025, right=.975, top=.76, bottom=.23, wspace=.15)
        fig.suptitle('Walking, payload & torso COM | schematic preview', fontsize=15, y=.96)
        fig.text(.5, .87, 'KINEMATIC ILLUSTRATION — NO PHYSICS / NO POLICY REPLAY',
                 ha='center', color='#a44125', fontsize=10, weight='bold')
        for i, ax in enumerate(axes):
            ax.set(xlim=(-85, 105), ylim=(-5, 205), aspect='equal')
            ax.axis('off')
            ax.set_title(('Reference sketch', f'Mouth object: {mass:g} g', 'Torso COM: +5 / -4 mm')[i], fontsize=10)
            ax.plot([-80, 100], [0, 0], color='#b5c4cc', lw=2)
            # Authored in-place stepping, identical in every panel. It is not
            # the recovered controller or the result of either modification.
            for side, color in ((np.pi, '#9baab6'), (0, '#226780')):
                p = phase+side
                foot = np.array([22*np.sin(p), 8+12*max(0, np.cos(p))])
                hip = np.array([0, 83])
                mid = (hip+foot)/2
                d = foot-hip
                knee = mid+np.array([-d[1], d[0]])/np.linalg.norm(d)*np.sqrt(48**2-np.dot(d,d)/4)
                ax.plot([hip[0],knee[0],foot[0]], [hip[1],knee[1],foot[1]], color=color, lw=7, solid_capstyle='round')
                ax.plot([foot[0]-9,foot[0]+15], [foot[1],foot[1]], color='#dc9140', lw=6, solid_capstyle='round')
            ax.add_patch(Rectangle((-24, 78), 48, 49, fc='#c7dce4', ec='#226780', lw=2))
            ax.plot([5, 12], [126, 155], color='#226780', lw=7)
            ax.add_patch(Rectangle((-8, 150), 48, 30, fc='#f1f4f5', ec='#226780', lw=2))
            ax.add_patch(Circle((28, 171), 3, color='#263f4a'))
            ax.plot([40, 56], [153, 153], color='#dc9140', lw=6)
            if i==1:
                ax.add_patch(Rectangle((55, 145), 18, 18, fc='#29a5bb', ec='#226780'))
            cx, cz = (5, 100) if i==2 else (0, 104)
            ax.plot(cx,cz,'o',color='#b24364',ms=7)
            ax.plot([cx,cx],[0,cz],ls=':',color='#b24364',lw=1)
            if i==2:
                ax.plot(0,104,'o',mfc='none',mec='#b24364',ms=7)
                ax.annotate('offset example',xy=(cx,cz),xytext=(29,120),fontsize=7,
                            arrowprops={'arrowstyle':'->','color':'#b24364'})
        fig.text(.5,.15,'Same prescribed motion in all panels; changes do not drive or validate this gait.',ha='center',fontsize=9)
        fig.text(.5,.105,'Pink marker = torso COM setting only, not whole-robot COM. Sketch dimensions are illustrative.',ha='center',fontsize=8)
        fig.text(.5,.055,'Values: saved mouth-grasp preset + archived COM test. No stability or carrying-capacity claim.',ha='center',fontsize=8,color='#555555')
        buf=io.BytesIO()
        fig.savefig(buf,format='png',facecolor='white')
        plt.close(fig)
        buf.seek(0)
        frames.append(Image.open(buf).convert('RGB'))
    out=ROOT/'media'
    out.mkdir(exist_ok=True)
    frames[6].save(out/'motion-illustration-preview.png')
    frames[0].save(out/'motion-illustration.gif',save_all=True,append_images=frames[1:],duration=80,loop=0,optimize=True)
    with Image.open(out/'motion-illustration.gif') as gif:
        assert gif.n_frames==48 and gif.size==(900,450)
        durations=[]
        for n in range(gif.n_frames):
            gif.seek(n); gif.load(); durations.append(gif.info['duration'])
    report={'kind':'authored kinematic illustration, not physics simulation',
            'frames':48,'size':[900,450],'duration_ms':sum(durations),'physics_run':False,
            'payload_g':mass,'torso_com_offset_mm':[5,-4],
            'sources':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (preset_path,test_path)},
            'gif_bytes':(out/'motion-illustration.gif').stat().st_size}
    (out/'motion-illustration.json').write_bytes((json.dumps(report,indent=2)+'\n').encode('utf-8'))
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    main()
