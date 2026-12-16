# Penguin-inspired gait — recovered experiment

This is a separate simulation/controller experiment, not the user's hardware policy-test video and not an RL training result.

`historical/duck_gait.py` implements mirrored low foot trajectories, inverse kinematics, torque-limited joint control and gradual starts/stops. `duck_posture.py` holds a low joint pose. Parameters in `historical/poses/penguin.json` are period 0.65 s, foot travel 0.020 m, lift 0.006 m, hip sway 0.30 rad and ramp 1.5 s.

Snapshots were extracted from historical file-write records. They are **not a coherent final checkout**; some recorded commands exited nonzero, and subsequent incremental edits have not all been recovered. The manifest preserves per-file timestamps and exit status. These are evidence timestamps, not fabricated commit dates.

The archived README reports 60 s / about 1.54 m, trunk-origin height 8.67–9.00 cm, and stopping distance about 1.66 cm. Those are **unverified historical narrative claims**: the referenced `artifacts/verification.json` and penguin walk GIF are absent. Do not use them as freshly measured results or physical robot performance.

Missing: original `D:/Microduck`, `duck_viewer.py`, `duck_controls.py`, `duck_tempo.py`, pinned vendor assets/policies and final integration changes. The old setup recovery tests currently fail; the original source is retained without silently repairing history.

Run `python -B tools/audit.py` from the repository root for the supported offline audit. Full simulator execution remains unverified and is not advertised as one-command reproducible.

## Controller parameter illustration

![Penguin controller parameter illustration](media/controller-parameters.png)

Created during documentation on 2026-12-07 from the recovered [controller](historical/duck_gait.py) and [configuration](historical/poses/penguin.json). This is an explanatory plot of command equations, **not an original simulation frame, measured foot trajectory, performance comparison or hardware test**.

| Visible implementation | What the plot explains |
|---|---|
| Low Cartesian foot targets before inverse kinematics | 20 mm forward travel and 6 mm lift; smooth swing, linear stance return |
| Left/right phase offset | Half-cycle alternation with a 0.65 s cycle and 30% swing fraction |
| Hip-roll command | Sinusoidal sway with 0.30 rad amplitude at full blend weight |
| Start/stop envelope | Smoothstep joint-target blending over 1.5 s from fully stopped/moving states |

The equations precede IK solving, 200-sample joint-table interpolation, torque clipping and physical contacts. Actual motion can differ. The ramp graph is joint-target blend weight, not speed or stopping distance. These are implementations visible in the recovered snapshot; no before/after improvement is claimed without matched baseline records.

To regenerate the PNG, use an environment with NumPy and Matplotlib and run from the repository root:

```sh
python -B tools/render_penguin_parameters.py
```

This command does not import MuJoCo, download assets, run training or replay a simulation. The historical `render_body_head_comparison.py` describes a separate planned comparison, but its required `duck_tempo.py`, configuration and resulting PNG/GIF were not recovered. Its title alone is not evidence of improved head stability.
