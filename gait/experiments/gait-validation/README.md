# MicroDuck 步态验证 · 阶段 3

[English](README.en.md) · [实验报告](REPORT.md) · [来源及许可](THIRD_PARTY.md) · [独立复现记录](VERIFICATION-stage-3.md)

起步第一秒发送 0.40 m/s 命令，14 次优化试验均在 0.40 秒出现首次合格抬脚，原装和带壳各通过 7/7。相比起步较慢的航向反馈对照组，侧向漂移通常增大。

## 复现

在本目录使用 Python 3.13，按终端类型激活环境。项目附带固定版本的策略、MJCF、所需 STL 网格与 BAM 运行文件。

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

每次仿真使用新的输出标签。归档结果见 [startup_validation_control_baseline](results/startup_validation_control_baseline/summary.json) · [startup_validation_control_shell](results/startup_validation_control_shell/summary.json) · [startup_validation_pulse40_baseline](results/startup_validation_pulse40_baseline/summary.json) · [startup_validation_pulse40_shell](results/startup_validation_pulse40_shell/summary.json)。实验为平地 CPU 仿真。

前两阶段的独立复现记录见[原装与带壳](VERIFICATION-stage-1.md)和[航向反馈](VERIFICATION-stage-2.md)。用以下命令复现初态 0 的参数探查。

```text
python optimize_startup.py --label repro_probe --seeds 0 --workers 2 --profile gate4 4 1 .3 0 --profile gate6 6 1 .3 0 --profile pulse35 0 0 .35 2 --profile pulse40 0 0 .4 1 --profile pulse50 0 0 .5 1
```

## 回放

- 原装与带壳 · [GIF](replay/paired_seed_0_1x.gif) · [逐帧图](replay/contact_sheet_seed_0.png)
- 航向反馈 · [GIF](replay/paired_seed_0_1x_heading.gif) · [逐帧图](replay/contact_sheet_seed_0_heading.png)
- 原装起步 · [GIF](replay/paired_seed_0_1x_startup_baseline.gif) · [逐帧图](replay/contact_sheet_seed_0_startup_baseline.png)
- 带壳起步 · [GIF](replay/paired_seed_0_1x_startup_shell.gif) · [逐帧图](replay/contact_sheet_seed_0_startup_shell.png)

回放使用 Pollen Robotics 几何，展示仿真步态和测试壳，按 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) 分享。详见[署名与改动](THIRD_PARTY.md)。

若环境支持 MuJoCo OpenGL，可重新生成一组对比回放。命令为 `python replay.py --startup-case shell --output replay-local`。
