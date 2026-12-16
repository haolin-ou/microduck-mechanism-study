# 官方 v5 行走策略 / Official v5 walking policy

本地 `hf-policies-v5-velstand.onnx` 是 Pollen Robotics 的 `velstand.onnx`。发布方的 v5 标签指向 `99e9e7bd11b0b1f8744434a3e255993776fd3888`。官方 Git LFS 指针记录了 793,705 字节和下方 SHA-256。本地文件的大小与实算 SHA-256 均匹配。发布清单将其列为 XL330 默认行走策略，输入 61 维、输出 14 维、控制频率 50 Hz。随包模型卡和发布清单的 Git blob 也与该固定版本完全一致。

The local ONNX matches Pollen Robotics’ published v5 `velstand.onnx` by byte count and SHA-256. The pinned manifest identifies it as the default XL330 walking policy, with 61 inputs, 14 outputs and a 50 Hz control rate. The bundled model card and manifest match the pinned Git blobs byte for byte.

```text
SHA-256  1c659be55da94bc5753b707de5c6a3e7c49931e05ca3b6991615cef1a8ba9a45
Bytes    793705
```

- [官方标签 / Official tags](https://huggingface.co/api/models/pollen-robotics/microduck-policies/refs)
- [固定版本模型卡 / Pinned model card](https://huggingface.co/pollen-robotics/microduck-policies/raw/99e9e7bd11b0b1f8744434a3e255993776fd3888/README.md)
- [固定版本发布清单 / Pinned manifest](https://huggingface.co/pollen-robotics/microduck-policies/raw/99e9e7bd11b0b1f8744434a3e255993776fd3888/manifest.json)
- [官方 LFS 指针 / Official LFS pointer](https://huggingface.co/pollen-robotics/microduck-policies/raw/99e9e7bd11b0b1f8744434a3e255993776fd3888/velstand.onnx)
- [官方权重下载 / Official weights download](https://huggingface.co/pollen-robotics/microduck-policies/resolve/99e9e7bd11b0b1f8744434a3e255993776fd3888/velstand.onnx)
