# MicroDuck V5 · 貼身收翼 / Folded wings

**外觀研究版，尚有運動干涉。** 171 組延伸姿態中有 62 組檢出接觸。請勿直接以此版作為全行程實機配置。

**Appearance study with known collisions.** Contact was detected in 62 of 171 extended poses. This assembly is intended for static review.

[FreeCAD 整機 / Assembly](https://media.githubusercontent.com/media/haolin-ou/microduck-mechanism-study/main/cad/folded-wings-v5/MicroDuck_V5.FCStd) · [左翼 / Left](WingLeft.step) · [右翼 / Right](WingRight.step) · [鴨嘴 / Bill](Bill.step) · [胸甲 / Cover](Chest.step) · [胸甲原生幾何 / Cover BREP](Chest.brep)

![Front, side and rear detail](fit.png)

翼根回到側殼，翼尖向內收。左側殼投影覆蓋率從 V4 的 5.48% 增至 72.12%。翼鏡是 FreeCAD 顯示面，STEP 零件以毫米表示，沿用 trunk_base 座標。胸甲背面開窗，改模建議使用 BREP，STEP 嚴格布林檢查有容差警告。

The wing roots sit on the side shells and the tips turn inward. The left wing covers 72.12% of the side shell in orthographic projection. STEP solids use the trunk_base frame in mm. FreeCAD includes separate colour surfaces. Use the BREP for cover edits because the STEP round trip triggers a curve tolerance warning in strict Boolean checks.

![V4 above and V5 below](comparison.png)

| 延伸抽樣 / Extended test | 有接觸的姿態 / Poses with contact |
|---|---:|
| 左髖 / Left hip | 27 / 36 |
| 右髖 / Right hip | 27 / 36 |
| 頭頸 / Head and neck | 8 / 99 |

A pose counts once even if it contacts both wings. In separate 5° pitch scans the first contacts from neutral occur at +35° left and −35° right. One of four right gait samples contacts the wing. No continuous range, camera field of view or adhesive strength has been verified.

[Pose records](extended-check.json) · [Projected area](profile.json) · [Wing measurements](wing_build.json) · [Bill checks](check.json) · [Cover volume](weight.json)

CAD revision by haolin. Derived from the [rounded assembly](../rounded-base/) and [raised wings](../raised-wings/). [Pollen Robotics MicroDuck and community credits](../rev-b/) · [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
