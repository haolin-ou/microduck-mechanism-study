# MicroDuck HD1910 · Rev B 維修模組 CAD 草案
**Service modules for MicroDuck HD1910 · Rev B CAD draft**

[繁體中文](#zh) · [English](#en) · [裝配 STEP / Assembly STEP](Microduck_revB_new_modules.step) · [分件索引 / Parts index](PARTS_INDEX.csv)

![Rev B 靜態參考裝配 / Rev B static reference assembly](views/assembly.png)

金色為維修模組，灰色為保留的參考硬體。下載的裝配 STEP 收錄金色模組。  
Gold shows the service modules included in the assembly STEP. Grey shows retained reference hardware.

| 頭部檢修件 · Head service parts | 軀幹與板卡托架 · Trunk and board carriers |
|---|---|
| [![頭罩、面框與攝影機插盒 / Head shell, fascia and camera cartridge](views/head.png)](head/) | [![側蓋與前檢修罩移開後的托架 / Carriers with side covers and front guards displaced](views/trunk.png)](trunk/) |

<a id="zh"></a>
## 繁體中文

這套草案讓攝影機、揚聲器、電池和板卡可以分別拆裝，另為頸部線束與腿部設計了可拆護罩。四個分件目錄共提供 **33 對 FreeCAD（FCStd）與 STEP 檔案**。左右頸部共用兩種設計，合計 **31 種不同幾何、36 個裝配實例**。尺寸單位為毫米。[裝配次序](ASSEMBLY_SEQUENCE.md) · [緊固件清單](fastener_BOM_summary.csv)

**驗證範圍。** 在原機構的關節零位，已檢查維修件彼此間的 27 對配合，以及維修件與 HD1910 間的 33 對配合。報告另記錄兩處軸承與近似網格的名義接觸。運動行程、列印公差、強度與實機裝配仍待驗證。[靜態檢查摘要](VALIDATION_SUMMARY.json)

**膝部護罩的已知干涉。** 以原 MJCF 膝軸每 15° 取樣一次，左右膝各測 −90° 至 +90° 的 13 個姿態，其餘關節固定。右膝在 −45° 時，上下腿前夾具有約 396 mm³ 交疊。此版需要調整夾具位置並重新檢查運動間隙。[逐姿態結果](knee_samples.json)

### 開源社群參考資料

| 來源 | 本次參考或保留的內容 |
|---|---|
| Pollen Robotics 的 MicroDuck 與 ROBOTIS DYNAMIXEL XL330 | 使用原機構 MJCF 的關節樹、零位姿態及標記為 XL330 的舵機位置。Rev B 沿用關節軸線，在這些位置放入飛特 HD1910 廠商 STEP 以檢查配合。H01 參考原頭殼外廓，H03 與 H05 沿用頭部機構的攝影機光軸及 28 × 28 mm 孔組。[上游模型][pollen] |
| kissqy 的頸部固定片 | 左右固定片 STL 提供 11 × 20 × 2 mm 外形、5 × 16 mm 孔距及約 2.3 mm 孔徑。N01 沿用介面並加上側翼，N02 為可拆線束蓋。[列印件資料][neck] |
| kissqy 倉庫中的 HUB 與 IMU 工程 | T06、T08 托架依板框與安裝孔配置。靜態模型採用的 1.6 mm 板厚為假設值。[HUB 工程][hub] · [IMU 工程][imu] · [板座標](imu_mounting_frame.json) |
| kissqy 的香蕉板說明 | 依 NP-F550 電池、香蕉板與臥式 AMP2.0 插頭的相對位置安排檢修方向。T12 保留社群接觸夾座核心，新增外側固定耳。插針配合、接觸壓力與線束彎曲空間仍待實測。[電池介面說明][battery] |
| 飛特舵機社群適配（FT v2.2） | 腿罩與夾具參考 FT v2.2 大腿及小腿 STEP 的輪廓和截面。H06 保留社群舵機座核心，新增維修側軌。 |

資料授權：Pollen Robotics 與機械行者Robo 的社群模型衍生幾何沿用 [CC BY-NC-SA 4.0][cc]。kissqy 板卡設計資料的適用範圍與條款見[硬體授權說明][hw]及[授權全文][terms]。

<a id="en"></a>
## English

The camera, speaker, battery and circuit boards can be serviced separately. Removable guards cover the neck wiring and legs. The four part directories contain **33 pairs of FreeCAD (FCStd) and STEP files**. The left and right neck assemblies reuse two designs, giving **31 distinct geometries and 36 installed instances**. Dimensions are in millimetres. [Assembly sequence](ASSEMBLY_SEQUENCE.md) · [Nominal fasteners](fastener_BOM_summary.csv)

**Validation.** Static checks at the source joint zero pose covered 27 module-to-module pairs and 33 pairs involving the HD1910. The report also records two nominal contacts between bearings and approximated meshes. Motion range, print tolerances, strength and physical assembly still need testing. [Static check summary](VALIDATION_SUMMARY.json)

**Known knee-guard interference.** Each knee was sampled about its source MJCF axis at 15° intervals from −90° to +90°, with other joints fixed. At −45° on the right knee, the upper and lower front clamps overlap by about 396 mm³. The clamp placement needs revision and a new motion-clearance check. [Sample results](knee_samples.json)

### Community references

| Source | How Rev B uses it |
|---|---|
| Pollen Robotics MicroDuck and ROBOTIS DYNAMIXEL XL330 | The source MJCF supplies the joint tree, zero pose and servo placements labelled XL330. Rev B keeps those axes and checks fit with the manufacturer's HD1910 STEP at those placements. H01 follows the source head envelope. H03 and H05 retain the camera axis and 28 × 28 mm mounting pattern from the head mechanism. [Upstream model][pollen] |
| kissqy neck plates | The left and right STLs supplied the 11 × 20 × 2 mm outline and 5 × 16 mm pattern of approximately 2.3 mm holes. N01 adds wings to that interface. N02 adds a removable cable lid. [Print references][neck] |
| HUB and IMU projects in kissqy's repository | Board outlines and mounting holes set the geometry of the T06 and T08 carriers. The 1.6 mm board thickness is an assumption. [HUB project][hub] · [IMU project][imu] · [Board coordinate frame](imu_mounting_frame.json) |
| kissqy battery interface notes | The NP-F550, banana-contact board and horizontal AMP2.0 plug informed the proposed service direction. T12 retains the community contact-holder core and adds mounting ears. Pin fit, contact pressure and cable bend clearance still need physical checks. [Battery interface][battery] |
| Community FT v2.2 HD1910 adaptation | The leg guards and clamps follow thigh and shin outlines and cross-sections from the FT v2.2 STEP parts. H06 retains the community servo-seat core and adds service rails.  |

Geometry derived from community models by Pollen Robotics and 機械行者Robo retains [CC BY-NC-SA 4.0][cc]. For kissqy's board designs, see the [hardware licence scope][hw] and [full terms][terms].

[pollen]: https://github.com/pollen-robotics/microduck_rl
[neck]: https://github.com/kissqy/Microduck-kissqy/tree/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/3d-print-frankenduck
[hub]: https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/ProPrj_DXL_HUB_V3_2026-11-14.epro2
[imu]: https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/ProPrj_imu_to_dxl_RevA_V1_2026-11-13.epro2
[battery]: https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/BANANA-POWER.md
[cc]: https://creativecommons.org/licenses/by-nc-sa/4.0/
[hw]: https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/hardware/LICENSE
[terms]: https://github.com/kissqy/Microduck-kissqy/blob/44eb2b911a48539d3b52573edc2ffe2d3d86f24b/microduck-hd1910/LICENSES/Personal-NonCommercial.txt
