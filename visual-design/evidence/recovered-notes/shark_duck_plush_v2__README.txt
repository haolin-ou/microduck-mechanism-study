# 鲨鱼帽小黄鸭 · 毛绒重做版

按照用户原始参考图重做了小圆脸、黑亮眼睛、矮圆身体、柔软帽口和蓬松长绒。使用本机 Blender 4.5.4 LTS / Cycles / OptiX 制作和渲染。

- `output/shark_duck_plush_v2.blend`：可编辑源文件，原始参考图已打包。
- `output/standing.png`：1800 × 1800 站立效果图。
- `output/small-step.png`：1800 × 1800 小步抬脚效果图。
- `build_plush.py`：完整建模与渲染源脚本。
- `output/verification.json`：实际重开工程和读取图片后的验证记录。

在 Blender 顶部场景菜单切换两种姿势。站立为第 1 帧，抬脚为第 24 帧。毛发使用原生 Curves：包含长短层次、弯曲、向下梳理及自然方向变化。可隐藏各集合中的“毛绒曲线”对象提高编辑速度。

重建：

```powershell
& 'E:\blender.exe' --background --factory-startup --python-exit-code 1 --python '.\build_plush.py' -- final
```

这是外观模型与摆姿，未进行内部机构、布料或行走仿真验证。
