# Stage 3 clean reproduction / 阶段 3 独立复现

The staged Git tree was exported into a fresh directory on Windows and run with the pinned Python 3.13.7 environment used for stage 1. To repeat the clean simulation spot check, use the final validation command in the README with seed 0.

在 Windows 上将 Git 暂存树导出到新的空目录，并使用阶段 1 的固定依赖环境在 Python 3.13.7 下测试。复跑时使用 README 的正式验证命令，将初态设为 0。

| Check / 检查 | Result / 结果 |
| --- | --- |
| Published input and evidence checksums / 输入与证据摘要 | 192/192 |
| Unit tests / 单测 | 8/8 |
| Seed 0 control and optimized runs, stock and shell / 初态 0 的原装、带壳对照与优化 | 4/4 accepted. All 16 saved arrays of each run matched its archived trace exactly. / 全部通过，逐次与归档的 16 个数组完全一致。 |
| Archived validation runs / 正式归档数据 | Recomputed startup measures and verified policy input slots for all 28 traces. / 复算全部 28 条轨迹的起步指标并核对策略输入。 |
| Optimized launch / 优化起步 | Exactly 50 consecutive 0.40 m/s command samples at the start of each of the 14 optimized traces. / 14 条优化轨迹均在起步时连续发出 50 个 0.40 m/s 样本。 |
| Archived acceptance / 归档验收 | Stock control 6/7, shell control 7/7, optimized stock 7/7, optimized shell 7/7. / 原装对照 6/7，带壳对照 7/7，原装优化 7/7，带壳优化 7/7。 |
| Replay regeneration / 回放重建 | Produced PNG contact sheets and GIFs for both stock and shell. / 原装和带壳均生成 PNG 逐帧图与 GIF。 |

Commands are in the [English README](README.en.md) and [中文 README](README.md).
