# Microduck 本地仿真

项目、Python、模型和缓存全部位于 **D:\Microduck**。

双击 **penguin-demo.cmd** 观看企鹅式低姿态行走：先站稳，再一摇一摆地向前迈小步，然后停下，循环演示。双击 **start.cmd** 则进入企鹅模式，等待键盘控制。

## 窗口操作

| 按键 | 作用 |
| --- | --- |
| W / 上箭头 | 企鹅模式下向前迈小步；松开后逐渐停稳 |
| G | 开启或关闭自动演示 |
| 空格 | 取消自动演示并逐渐停稳 |
| C | 依次切换企鹅步态 → 静态蹲姿 → 原行走模式，同时回到场景起点 |
| R | 复位当前模式，取消自动演示 |
| P | 暂停 / 继续 |
| Esc | 退出 |
| 鼠标左键拖动 / 滚轮 | 旋转视角 / 缩放 |

点击窗口后使用键盘。切到其他窗口会取消自动演示并让小鸭停下；企鹅步态的起停有约 1.5 秒的渐变，结束当前动作后恢复低姿态站立。W 会接管自动演示。

企鹅模式目前支持平地向前行走，有少量方向漂移，尚未实现后退、转向或不平地形适应。它是参考企鹅外观的低姿态步态演示，没有复刻企鹅的骨骼或生物力学。

原行走模式支持 W/S 或上下键前后走，A/Q/左键与 D/E/右键沿弧线转向，松键或空格停止；原策略实测前进约 0.14 m/s。静态蹲姿模式保持关节角度，不响应移动键。

## 调整姿态与步态

**poses/crouch.json** 保存低姿态的关节目标，joint_degrees 单位为度。左右膝目标约为 51.09 和 -51.09 度，髋和踝配合弯曲。root_height_m=0.092 只负责初始放置高度，实际持续高度由关节角度和物理支撑决定。它也是企鹅步态的基准姿态；步态要求腿部左右对称、髋侧倾基准为零。

**poses/penguin.json** 保存步态参数：

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| period_s | 0.65 | 左右两脚完成一个周期的秒数 |
| foot_travel_m | 0.020 | 脚端前后轨迹行程，米 |
| foot_lift_m | 0.006 | 抬脚轨迹高度，米 |
| hip_sway_rad | 0.30 | 髋侧摆目标幅度，弧度 |
| ramp_s | 1.5 | 起步与停步渐变时长，秒 |

修改后重启生效。当前组合已通过平地仿真验证，调整步幅、抬脚、摆幅或节奏后要重新验证平衡。设置超出关节范围或轨迹不可达时会报错。

企鹅与静态蹲姿采用独立的位置伺服，保留自由躯干、重力、接触和原模型的关节/力矩限制；原行走模式继续使用官方 ONNX 策略与 BAM。模式切换会复位，没有实现三种模式之间的连续动作过渡。上述配置位于 vendor 外，重跑 setup.cmd 不会覆盖。

## 启动与验证

```powershell
.venv\Scripts\python.exe -B duck_sim.py --posture penguin --demo
.venv\Scripts\python.exe -B duck_sim.py --posture crouch
.venv\Scripts\python.exe -B duck_sim.py --posture walk
.venv\Scripts\python.exe -B duck_sim.py --check
```

**check.cmd** 运行 30 项测试及 7 种物理场景检查。最新验收中，企鹅模式连续走了 60 秒，前移约 1.54 米，躯干坐标原点高度保持在 8.67–9.00 厘米；两脚都有单脚支撑阶段，停步距离约 1.66 厘米。躯干高度不是整只机器人的身高。

- artifacts/verification.json：测量结果。
- artifacts/penguin-walk.gif：实际仿真渲染的 8 秒动图。
- scripts/render_penguin_demo.py：重新生成动图。
- artifacts/last-error.txt：启动异常详情。

Python 与依赖已在 .runtime 和 .venv 中。资源缺失或重新部署时运行 **setup.cmd**；需要联网 Python 引导，下载和临时文件均在项目 .cache 内，不修改系统 PATH 或注册表。

## 代码与场景

- duck_sim.py：模式、物理步进、复位和验收。
- duck_gait.py：脚端轨迹、逆运动学、低姿态步态控制。
- duck_posture.py：静态蹲姿控制与姿态读取。
- duck_viewer.py：窗口、键盘、自动演示与相机。
- duck_controls.py：原行走模式的按键映射。
- vendor、policies、sources.json：固定版本的官方资源与来源记录。

自定义场景可从 vendor/microduck_rl/src/mjlab_microduck/robot/microduck/scene.xml 起步，通过 --scene 指定文件。场景需保留匹配的机器人与传感器；更改地形后需重新验证控制器。

## 来源与许可

- [Microduck RL](https://github.com/pollen-robotics/microduck_rl)：cb70b792312d559a4da09064d92009079671815f。
- [BAM](https://github.com/Rhoban/bam)：62bd8ce12154340be97e06f7f41a0ca8f116d967。
- [官方策略](https://huggingface.co/pollen-robotics/microduck-policies)：1b56c39；镜像下载核对固定 SHA256。
- 上游软件采用各自 Apache-2.0 许可；三维模型由上游声明为 CC BY-SA-NC，许可文件保留在 vendor 中。

只在本机仿真，没有连接实体机器人或启动策略训练。
