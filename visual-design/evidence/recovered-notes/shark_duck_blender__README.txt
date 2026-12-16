# 鲨鱼帽小黄鸭 · Blender 参考图外观

使用 Blender 4.5.4 LTS 在本机建模和 Cycles / OptiX 渲染。基于已有小鸡草案重做圆润比例、毛绒、鲨鱼侧鳍、上下软牙和抬脚摆姿。未调用 Lux3D 云端生成。

## 交付文件

- `output/shark_duck.blend`：可编辑工程，参考图已打包。
- `output/standing.png`：1600 × 1600 站立渲染图。
- `output/small-step.png`：1600 × 1600 小步抬脚渲染图。
- `build_shark_duck.py`：完整建模和渲染脚本。
- `reference.png`：本次用户提供的参考图。
- `output/verification.json`：重新打开工程和读取图片后的检查结果。

在 Blender 顶部切换场景：`01 站立 · 鲨鱼帽小黄鸭` 和 `02 小步抬脚 · 侧面`。对应帧为 1 和 24。身体、脸、左右翅膀、左右脚、鲨鱼帽均有独立集合和整组控制；毛发使用原生毛发粒子，可调长度、数量与子粒子。

从本目录重建：

```powershell
& 'E:\blender.exe' --background --factory-startup --python-exit-code 1 --python '.\build_shark_duck.py' -- final
```

本文件为参考图外观设计；抬脚是外观摆姿。未验证内部机械、硬件装配、布料碰撞或真实行走稳定性。
