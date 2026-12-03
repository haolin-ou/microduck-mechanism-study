# 新外形机器人 · 原硬件实验版

更新：2026-10-12。先沿用原电机和主要硬件，在原约27 cm尺度上验证新的外形、收拢和前滚翻。

## 直接操作

双击工作区 `打开新机器人仿真.cmd`。程序先站稳，再打开独立窗口。点击窗口后接受键盘输入，切换到其他窗口时自动暂停。

| 操作 | 按键 |
|---|---|
| 前进 / 后退 | W / S 或上下方向键 |
| 左转 / 右转 | A / D 或左右方向键 |
| 停止行走 | 松开按键，或空格 |
| 收拢 / 展开 | F |
| 前滚翻试验 | T |
| 复位 | R |
| 暂停 / 继续 | P |
| 碰撞形状显示 | X |
| 旋转 / 缩放视角 | 鼠标左键拖动 / 滚轮 |
| 恢复视角 / 退出 | Home / Esc |

首次滚翻建议保持站立两秒后按 T。F 是保留硬件间隙的78%收拢姿态，会以前部接地支撑，不等于图片中的完整球形；再次按 F 展开恢复。T 独立运行作者的滚翻策略，不需要先按 F。

## 这一版实际改了什么

保留原14个 XL330 电机、BAM电机模型、关节安装位置、转轴、限位、电池和主要电子件。**腿部驱动骨架这一版仍沿用原设计**，新增的是分段护板、圆脚与安装让位；尚未重新设计连杆长度和关节布局。

参考图转化为奶白头罩、紫色侧盖和弧板、黑色双镜头、珊瑚色嘴部与脚圈、可向后让位的被动顶部环。共39个新增实体零件。头部前后轮廓借用作者已经可翻滚的非对称曲线，横向加宽30%；可见外壳与接触形状采用同一轮廓。躯干罩按实际翻滚轨迹补足电机和轴承的让位开孔，碰撞用三角薄片保留这些孔。

站稳后的整机约长148 × 宽151 mm；主体高272 mm，顶部环竖起时总高约299 mm。因此主体保留原高度级别，竖起的环会增加整体高度。当前估算总质量约706 g；原版约737 g。质量来自封闭CAD体积和假设密度（硬塑料1250、软胶1100 kg/m³），并扣除被替换旧壳的估计质量，尚非称重结果。壁厚主参数1.2 mm，强度和紧固设计尚未完成。

## 仿真与验收边界

200 Hz物理积分、50 Hz策略控制，沿用原7.4 V BAM和约±0.9634 Nm力矩上限。移动、收拢和滚翻均由电机目标驱动自由根节点，不用关键帧搬动整机，不施加额外外力。键盘直行增加航向反馈，仅调整原策略的转向命令，仍有横向漂移。

滚翻使用作者原始ONNX行为策略，执行3秒后交还站立策略。测试区分动作阶段的地面支撑与随后的恢复，不把站稳时间混入滚翻支撑率。成功须同时满足连续旋转约一周、接地翻滚、向前移动和持续恢复站立。

**这是可操作的仿真实验样机。** 原硬件的碰撞覆盖仍不完整，因此另外用CAD实体布尔交集检查采样轨迹。采样通过不等于整个关节工作空间、制造公差、电缆、螺钉、承载强度或真机动作已经验证。翻滚扰动试验只覆盖质量/惯量整体±5%、地面摩擦±10%，不能泛化为现实成功率。

**当前站立、行走、收拢和展开通过；前滚翻未通过，0.4秒时头壳与颈部电机还有157.4 mm³实体交叠。** 之前710.7 g版本曾在简化碰撞下完成翻滚，但补足更准确的躯干接触后，当前705.6 g模型不再通过；旧版14/20扰动结果不适用于当前模型。最终动作结果见同目录 `TEST_RESULTS.md`。历史报告保留用于解释形状迭代，当前结果以 `FINAL_verification.json` 与 `FINAL_clearance_*.json` 为准。

## 文件

- 本工作区 `reference_robot/`：模型生成、运行、物理验证和安装间隙检查代码。
- `D:/Microduck/designs/reference_robot/scene.xml`：当前独立场景。
- `D:/Microduck/designs/reference_robot/robot.xml`：刚体、质量、惯量、关节与碰撞。
- `D:/Microduck/designs/reference_robot/parts.json`：39个新零件及替换质量的明细。
- `D:/Microduck/designs/reference_robot/meshes/`：可查看的分件OBJ网格。
- `D:/Microduck/designs/reference_robot/artifacts/`：三视图、真实物理运动GIF和原始测试JSON。
- `rolling_clearance_cutouts.json`：躯干罩动态让位切口及轨迹来源。

原 `D:/Microduck/vendor/` 作者资源未覆盖。策略来源固定在Pollen Robotics的Microduck策略仓库提交 `1b56c396825c052a4e26e95cf2b8d8298af9e9b4`；下载来源及SHA256见 `D:/Microduck/designs/reference_robot/policies/provenance.json`。

## 重建与复测

在本工作区用PowerShell执行：

```powershell
& 'D:\Microduck\.venv\Scripts\python.exe' -B reference_robot/build_model.py
& 'D:\Microduck\.venv\Scripts\python.exe' -B -m unittest discover -s reference_robot -p 'test_*.py' -v
& 'D:\Microduck\.venv\Scripts\python.exe' -B reference_robot/verify_motion.py --help
& 'D:\Microduck\.venv\Scripts\python.exe' -B reference_robot/check_clearance.py --all-parts --pose folded
& 'D:\Microduck\.venv\Scripts\python.exe' -B reference_robot/render_preview.py --only all
```

`build_model.py --conservative` 可做“保留旧壳全部质量再加新壳”的保守质量对照；该模式会重写当前实验场景，切换后必须重新验证，不能套用默认质量版本的测试结果。
