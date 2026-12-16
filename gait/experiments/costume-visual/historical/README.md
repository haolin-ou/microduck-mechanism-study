# 小鸡服装 · Microduck 仿真

双击上一级目录的 **打开小鸡服装仿真.cmd**。窗口会先站稳，再循环演示前进和停止。窗口标题为 `Microduck - Chick Costume Physics`。

这是原有 Microduck 在 MuJoCo 中实际运行的仿真，小鸡外壳随原身体、头部和脚部运动。服装是刚性视觉外观，不增加质量或碰撞；不模拟布料、衣服受力、穿戴负载或服装碰撞。使用 `D:/Microduck` 的原控制器、策略和 Python 环境，生成的模型及截图保存在本目录。

| 操作 | 功能 |
| --- | --- |
| W / ↑ | 按住前进，松开停止；会退出自动演示 |
| 空格 | 停止，退出自动演示 |
| G | 开关自动行走演示 |
| V | 切换小鸡服装与原机械外观 |
| H | 开关鲨鱼帽；机械视图始终隐藏帽子 |
| X | 显示或隐藏原碰撞几何 |
| C | 依次切换小鸡步态、原步态、企鹅步态、蹲姿，并重置 |
| R / P / Esc | 重置 / 暂停与继续 / 退出 |
| 鼠标左键拖动 / 滚轮 | 环绕观察 / 缩放 |

仅原步态支持 S / ↓ 后退、A / Q / ← 左转、D / E / → 右转。窗口失去焦点后停止移动并关闭自动演示；重新点击窗口后按 G 可继续。

命令行（PowerShell，在上一级目录运行）：

```powershell
& 'D:\Microduck\.venv\Scripts\python.exe' -B '.\chick_costume\run.py' --frames 240 --screenshot '.\chick_costume\artifacts\preview.png'
& 'D:\Microduck\.venv\Scripts\python.exe' -B '.\chick_costume\run.py' --no-demo
```

`--frames` 指定渲染帧数并自动关闭；`--screenshot` 保存关闭前最后一帧（包含窗口文字）。出现异常时查看 `artifacts/last-error.txt`。
