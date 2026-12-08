# MicroDuck HD1910 模块化维护件 · Rev B 草案

从 [36 个维护件实例的装配 STEP](Microduck_revB_new_modules.step) 查看各模块的相对位置，单位为毫米。单件目录提供 33 对 FCStd 和 STEP。颈部左右复用两种设计，共计 31 种不同几何。参见[分件与贡献索引](PARTS_INDEX.csv)、[装配顺序](ASSEMBLY_SEQUENCE.md)和[名义紧固件清单](fastener_BOM_summary.csv)。

Rev B 重点改了摄像头与扬声器的拆装、侧盖与板卡托架、电池仓、线束护罩及腿部夹具。模型按源关节零位检查，新维护件间查了 27 对，与 HD1910 查了 33 对。报告记录了两处轴承与近似网格的名义接触。运动行程、打印公差、强度和实物装配仍待验证。[静态检查摘要](VALIDATION_SUMMARY.json)

### 致谢与设计来源

| 来源 | Rev B 中的具体用途 |
|---|---|
| Pollen Robotics 的 MicroDuck 与 ROBOTIS DYNAMIXEL XL330 | 装配脚本读取原机器人 MJCF 的关节树、零位姿态和标记为 XL330 的舵机位置，以躯干底座为坐标基准，保留原关节轴线。Rev B 在这些位置放置飞特 HD1910 厂商 STEP 来检查静态配合。H01 参考源头壳外廓，H03/H05 延用摄像头光轴和 28 × 28 mm 孔组，这些尺寸来自头部机构。 [原设计](https://github.com/pollen-robotics/microduck_rl) · [本次使用的模型副本](https://github.com/fanhao375/microduck-replica/tree/bd87e854c2266e318c0f00fa425ecb87a290328e/software/training/src/mjlab_microduck/robot/microduck) |
| kissqy 的颈部打印件 | 从左右固定片 STL 量得 11 × 20 × 2 mm 外形及 5 × 16 mm 四孔中心距，孔径约 2.3 mm。N01 沿用接口并增加侧翼，N02 增加可拆线束盖。整机定位还使用了 MJCF 中左右颈片的姿态。[打印件目录](https://github.com/kissqy/Microduck-kissqy/tree/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/3d-print-frankenduck) |
| kissqy 仓库中的板卡工程 | T06 的 HUB 托架与 T08 的 IMU 托架按工程内的板框和安装孔布置。静态检查中采用的 1.6 mm 板厚为假设。[HUB 源工程](https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/ProPrj_DXL_HUB_V3_2026-11-14.epro2) · [IMU 源工程](https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/ProPrj_imu_to_dxl_RevA_V1_2026-11-13.epro2) · [板坐标说明](imu_mounting_frame.json) |
| kissqy 的香蕉板说明 | 参考 NP-F550 电池、香蕉板及卧式 AMP2.0 插头的相对关系，安排检修方向。T12 保留社区接触夹座的实体核心和位置，增加外侧固定耳。插针尺寸、接触压力及线束弯曲空间待实测。[香蕉板说明](https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/BANANA-POWER.md) |
| 机械行者Robo 的飞特适配，经 fanhao375 发布 | 腿罩与夹具参考 FT v2.2 大腿及小腿 STEP 的轮廓和截面。H06 保留社区舵机座核心并增加维护侧轨。飞特适配工作已有上游基础。[FT v2.2](https://github.com/fanhao375/microduck-replica-cad/releases/tag/v2.2) |

本目录记录 AI 辅助的结构改动。基于 Pollen Robotics 模型与机械行者Robo 几何的衍生设计沿用 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)。kissqy 的板卡设计资料以[硬件许可范围](https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/LICENSE)和[对应许可正文](https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/microduck-hd1910/LICENSES/Personal-NonCommercial.txt)为准。飞特厂商舵机 STEP 仅用于本地校核。本次下载内容为维护模块与说明，整机参考装配另存于设计工作区。

