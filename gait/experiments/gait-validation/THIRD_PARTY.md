# 第三方来源与许可 / Third-party sources and licenses

## 策略 / Policy

Pollen Robotics 官方 v5 VelStand ONNX。本地文件与固定版本 v5 的公开 LFS SHA-256 和大小匹配，其模型卡标注 Apache-2.0。 / Official Pollen Robotics v5 VelStand. The local ONNX matches the pinned v5 LFS SHA-256 and size, and the model card declares Apache-2.0. [来源 / Source](sources/policy/SOURCE.md) · [许可范围 / License scope](sources/policy/NOTICE.md)

## MJCF、STL 与回放 / MJCF, STL and replays

原始几何作者为 Pollen Robotics。随包 STL（来自已核对的 47 个本地 STL） 与复刻训练快照中的对应 Git blob 完全一致。模型 XML 与官方基线逐行文本一致，本地副本的行结束符不同。Pollen Robotics 的原始基线说明使用非商用、相同方式共享的网格许可，后续固定提交明确 STL 为 CC BY-NC-SA 4.0，MJCF XML 为 Apache-2.0。 / Pollen Robotics authored the original geometry. The bundled STL files come from 47 local STL Git blobs that match the replica training snapshot. The MJCF matches the official base line for line, with different line endings. The pinned official clarification specifies CC BY-NC-SA 4.0 for the STL meshes and Apache-2.0 for the MJCF. [训练快照 / Training snapshot](https://github.com/fanhao375/microduck_rl/tree/d9e1926c5220a0eb79fa5aab9df7b336f8e9a226/src/mjlab_microduck/robot/microduck) · [原始基线 / Original base](https://github.com/pollen-robotics/microduck_rl/tree/d424a0c899f6b33cbd3daeb279913134349c0b63/src/mjlab_microduck/robot/microduck) · [官方许可澄清 / Official license clarification](https://github.com/pollen-robotics/microduck_rl/blob/7cc1961674f78d4fca7064fde715e0c9bcd7b9c4/LICENSE-MODELS.md)

本项目回放和接触表基于 Pollen Robotics 模型渲染，展示了模拟中的壳体和步态。公开这些渲染时附此署名、渲染变更说明与 CC BY-NC-SA 4.0 链接，并按此许可分享渲染。 / The replays and contact sheets render Pollen Robotics geometry and show the simulated shell and gait. Publish the renders with this attribution, a description of these changes and the CC BY-NC-SA 4.0 link, under the same license. [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)

## BAM

Rhoban BAM 固定在 `62bd8ce12154340be97e06f7f41a0ca8f116d967`，验证使用其 XL330 M6 模型及参数。该提交的许可证是 Apache-2.0。 / Validation uses Rhoban BAM’s XL330 M6 actuator model and parameters at `62bd8ce12154340be97e06f7f41a0ca8f116d967`. The upstream license at that commit is Apache-2.0. [固定源码 / Pinned source](https://github.com/Rhoban/bam/tree/62bd8ce12154340be97e06f7f41a0ca8f116d967) · [许可证 / License](https://github.com/Rhoban/bam/blob/62bd8ce12154340be97e06f7f41a0ca8f116d967/LICENSE)

The archive includes the BAM runtime modules, XL330 M6 parameters and [Apache license](third_party/bam/LICENSE). The vendor files are unchanged. The MJCF has a separate [Apache license copy](sources/model/LICENSE-MJCF). The validator adds the test floor, optional shell and BAM actuator setup at load time. The included STL files carry [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
