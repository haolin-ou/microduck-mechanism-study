"""Plot recovered controller commands, not simulated/measured robot motion.

Requires numpy and matplotlib. Run from any directory. No robot assets,
physics, policy inference, training or network access is used.
"""
import ast
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "experiments/penguin/historical"


def main():
    cfg = json.loads((SOURCE / "poses/penguin.json").read_text())
    tree = ast.parse((SOURCE / "duck_gait.py").read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef))
    constants = {n.targets[0].id: ast.literal_eval(n.value)
                 for n in cls.body if isinstance(n, ast.Assign)}
    phase = np.linspace(0, 1, 1001)

    def foot(p):
        # The Cartesian command equations in PenguinGait._make_table,
        # before inverse kinematics, interpolation and start/stop blending.
        u = (p - constants["swing_start"]) % 1
        fraction = constants["swing_fraction"]
        f = u / fraction
        swing = u < fraction
        x = cfg["foot_travel_m"] * np.where(
            swing, -.5 + f*f*(3-2*f), .5-(u-fraction)/(1-fraction))
        z = np.where(swing, cfg["foot_lift_m"]*np.sin(np.pi*f)**2, 0)
        return x*1000, z*1000

    x, z = foot(phase)
    _, right_z = foot((phase+.5) % 1)
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False,
                         "axes.spines.right": False})
    fig, axes = plt.subplots(2, 2, figsize=(11, 7))
    fig.subplots_adjust(top=.81, bottom=.13, hspace=.55, wspace=.30)
    fig.suptitle("Penguin gait | recovered controller parameters", fontsize=19, y=.97)
    fig.text(.5, .90, "COMMAND ILLUSTRATION ONLY — not a simulation replay or measured performance",
             ha="center", color="#9b3a20", fontsize=11)
    axes[0, 0].plot(x, z, color="#147d92", linewidth=2.5)
    axes[0, 0].set(title="Low foot target: 20 mm travel / 6 mm lift",
                   xlabel="Forward offset from crouch origin (mm)", ylabel="Vertical offset (mm)", ylim=(-1, 8))
    axes[0, 1].plot(phase*cfg["period_s"], z, label="Left", color="#147d92")
    axes[0, 1].plot(phase*cfg["period_s"], right_z, label="Right (+0.5 cycle)", color="#d87437")
    axes[0, 1].set(title="Alternating commands | cycle 0.65 s", xlabel="Cycle time (s)", ylabel="Foot target lift (mm)")
    axes[0, 1].legend(frameon=False)
    axes[1, 0].plot(phase, -cfg["hip_sway_rad"]*np.sin(2*np.pi*phase), color="#7b57a0")
    axes[1, 0].set(title="Hip-roll target | amplitude 0.30 rad", xlabel="Cycle phase", ylabel="Hip-roll target (rad)")
    t = np.linspace(0, cfg["ramp_s"], 301)
    envelope = t/cfg["ramp_s"]
    weight = envelope**2*(3-2*envelope)
    axes[1, 1].plot(t, weight, label="Start from rest", color="#147d92")
    axes[1, 1].plot(t, 1-weight, label="Stop from full envelope", color="#d87437")
    axes[1, 1].set(title="Joint-target blending | ramp 1.5 s", xlabel="Time since command change (s)", ylabel="Blend weight")
    axes[1, 1].legend(frameon=False)
    for ax in axes.flat:
        ax.grid(alpha=.18)
    fig.text(.05, .035, "Source: historical/duck_gait.py + historical/poses/penguin.json\n"
             "No contact dynamics, IK tracking error, body displacement or hardware validation is shown.", fontsize=9, color="#555555")
    output = ROOT / "experiments/penguin/media/controller-parameters.png"
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150, facecolor="white")
    plt.close(fig)
    print(output.relative_to(ROOT))


if __name__ == "__main__":
    main()
