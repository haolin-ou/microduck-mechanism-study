# Stage 2 clean reproduction / 阶段 2 独立复现

The staged Git tree was exported into a fresh directory on Windows and run with the pinned Python 3.13.7 environment used for stage 1.

在 Windows 上将 Git 暂存树导出到新的空目录，并使用阶段 1 的固定依赖环境在 Python 3.13.7 下测试。

| Check / 检查 | Result / 结果 |
| --- | --- |
| Published input and evidence checksums / 输入与证据摘要 | 98/98 |
| Unit tests / 单测 | 7/7 |
| Stock with feedback, seeds 0–2 / 原装航向反馈 | 3/3 accepted. All 16 saved arrays matched each archived trace exactly. / 全部通过，逐次与归档的 16 个数组完全一致。 |
| 20 g shell with feedback, seeds 0–2 / 带壳航向反馈 | 3/3 accepted. All 16 saved arrays matched each archived trace exactly. / 全部通过，逐次与归档的 16 个数组完全一致。 |
| Heading audit / 航向复算 | All 12 trajectories reproduced the archived heading audit values exactly. / 12 条轨迹复算结果与归档完全一致。 |
| Replay regeneration / 回放重建 | Produced the heading PNG contact sheet and GIF. / 生成航向反馈 PNG 逐帧图与 GIF。 |

Commands are in the [English README](README.en.md) and [中文 README](README.md).
