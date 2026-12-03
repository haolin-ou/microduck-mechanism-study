# 当前实验版验证结果

日期：2026-10-12。模型质量估计705.6335 g。最终模型 robot.xml SHA256：
`1ba01f4ce38507b6f79cb2935f7fcc9e772e0d80521fa22c50bd46deca3a11fd`

**可以交互测试行走和收拢；前滚翻尚未通过。**

| 项目 | 最终结果 |
|---|---|
| 站立10秒 | 通过，无非有限状态或物理警告 |
| 行走30秒 | 航向反馈模式通过；向前约4.086 m，横移约−0.815 m，仍有漂移 |
| 启停10次 | 通过 |
| 78%收拢 | 关节目标RMSE约0.07141 rad，处于前部接地的紧凑姿态 |
| 收拢后展开 | 通过，恢复站立 |
| 收拢实物间隙 | 26个实际姿态全部清空，无未知布尔检查项 |
| 前滚翻 | 未通过；2.8、3.0、3.2秒交还均未转完，最大前滚约2.114 rad |
| 滚翻实物间隙 | 未通过；0.4秒头壳与neck XL330交叠157.424 mm³，其余25个采样姿态清空 |
| 翻滚参数扰动 | 当前版本未运行，因为名义动作未通过 |
| 程序测试 | 模型6项、runtime13项通过；交互窗口有限帧启动通过 |

T键运行的是可重复观察失败的翻滚试验，不表示该动作已成立。剩余改进需要同时处理头颈运动空间、收拢接触轮廓与策略适配；增加电机力矩或把动作播放成动画不能解决结构问题。

上一个710.7 g版本的简化接触模型曾名义翻滚通过，扰动14/20通过。那个结果不适用于最终模型。最终碰撞修正把先前被简化接触掩盖的问题暴露出来，因此保留失败结果而非沿用旧结论。

## 证据

- [最终运动原始数据](D:/Microduck/designs/reference_robot/artifacts/FINAL_verification.json)
- [最终运动轨迹](D:/Microduck/designs/reference_robot/artifacts/FINAL_verification_traces.json)
- [折叠实体间隙](./FINAL_clearance_fold_705g.json)
- [滚翻实体间隙](./FINAL_clearance_roll_705g.json)
- [当前模型零件和质量明细](D:/Microduck/designs/reference_robot/parts.json)
- [外形三视图](D:/Microduck/designs/reference_robot/artifacts/structure-views.png)
- [行走物理预览](D:/Microduck/designs/reference_robot/artifacts/walk-trial.gif)
- [收拢与展开物理预览](D:/Microduck/designs/reference_robot/artifacts/fold-trial.gif)
- [前滚翻失败物理预览](D:/Microduck/designs/reference_robot/artifacts/roll-trial.gif)

作者原始模型资源SHA256保持 `99d23867e46e9d4748ff1398016b850f09fb6cf02a558c0272743b39ce3acf15`。原版对照在2秒策略切换下完成滚翻及20/20参数扰动；新壳改变接触几何后，不能自动继承原版能力。
