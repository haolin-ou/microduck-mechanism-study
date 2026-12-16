# Stage 1 clean reproduction / 阶段 1 独立复现

The staged Git tree was exported into an empty directory on Windows. A fresh Python 3.13.7 virtual environment installed the pinned requirements from PyPI. The checks below ran against that export.

在 Windows 上将 Git 暂存树导出到空目录，使用全新的 Python 3.13.7 虚拟环境从 PyPI 安装固定版本的依赖，并在导出目录中运行这些检查。

| Check / 检查 | Result / 结果 |
| --- | --- |
| Published input and evidence checksums / 输入与证据摘要 | 81/81 |
| Unit tests / 单测 | 7/7 |
| Stock, seeds 0–2 / 原装 | 3/3 accepted. All 16 saved arrays matched each archived trace exactly. / 全部通过，逐次与归档的 16 个数组完全一致。 |
| 20 g shell, seeds 0–2 / 带壳 | 3/3 accepted. All 16 saved arrays matched each archived trace exactly. / 全部通过，逐次与归档的 16 个数组完全一致。 |
| Replay regeneration / 回放重建 | Produced a PNG contact sheet and GIF. Renderer output can vary by environment. / 生成 PNG 逐帧图与 GIF，渲染字节随环境变化。 |

Commands are in the [English README](README.en.md) and [中文 README](README.md).
