# MicroDuck gait validation · stage 3

[中文](README.md) · [Report](REPORT.en.md) · [Sources and licenses](THIRD_PARTY.md) · [Clean-run evidence](VERIFICATION-stage-3.md)

Sending a 0.40 m/s command for the first second cut the first qualifying lift to 0.40 s in all 14 optimized runs. The stock and shell each passed 7/7. Lateral drift generally increased relative to the slow-start heading controls.

## Reproduce

From this directory, use Python 3.13 and run the setup for your shell. The pinned policy, MJCF, required STL meshes and BAM runtime files are included.

```text
python -m venv .venv
# Windows PowerShell
.venv\Scripts\Activate.ps1
# macOS / Linux (POSIX shell)
# . .venv/bin/activate
python -m pip install -r requirements.txt
python verify_checksums.py
```

```text
python -m unittest -v
python optimize_startup.py --label repro_startup --seeds 0 1 2 3 4 5 6 --workers 2 --profile control 0 0 .3 0 --profile pulse40 0 0 .4 1
```

Run each simulation with a fresh output label. The recorded results are in [startup_validation_control_baseline](results/startup_validation_control_baseline/summary.json) · [startup_validation_control_shell](results/startup_validation_control_shell/summary.json) · [startup_validation_pulse40_baseline](results/startup_validation_pulse40_baseline/summary.json) · [startup_validation_pulse40_shell](results/startup_validation_pulse40_shell/summary.json). This is CPU simulation on a flat floor.

Earlier clean runs: [stock and shell](VERIFICATION-stage-1.md) · [heading feedback](VERIFICATION-stage-2.md). To reproduce the exploratory comparison with initial condition 0, use:

```text
python optimize_startup.py --label repro_probe --seeds 0 --workers 2 --profile gate4 4 1 .3 0 --profile gate6 6 1 .3 0 --profile pulse35 0 0 .35 2 --profile pulse40 0 0 .4 1 --profile pulse50 0 0 .5 1
```

## Replay

- Stock and shell · [GIF](replay/paired_seed_0_1x.gif) · [Contact sheet](replay/contact_sheet_seed_0.png)
- Heading feedback · [GIF](replay/paired_seed_0_1x_heading.gif) · [Contact sheet](replay/contact_sheet_seed_0_heading.png)
- Stock startup · [GIF](replay/paired_seed_0_1x_startup_baseline.gif) · [Contact sheet](replay/contact_sheet_seed_0_startup_baseline.png)
- Shell startup · [GIF](replay/paired_seed_0_1x_startup_shell.gif) · [Contact sheet](replay/contact_sheet_seed_0_startup_shell.png)

The renders use Pollen Robotics geometry and show the simulated gait and optional test shell under [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). See the [attribution and changes](THIRD_PARTY.md).

If a MuJoCo OpenGL context is available, regenerate a comparison with `python replay.py --startup-case shell --output replay-local`.
