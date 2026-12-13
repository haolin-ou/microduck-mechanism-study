# MicroDuck · 抬翼與可拆胸甲 / Raised wings and removable breast cover

[整機下載 · FreeCAD assembly](https://media.githubusercontent.com/media/haolin-ou/microduck-mechanism-study/main/cad/raised-wings/MicroDuck_RaisedWings_Chest.FCStd) · [左翼 / Left](WingLeft.step) · [右翼 / Right](WingRight.step) · [胸甲 / Breast cover](Chest.step)

上排是[圓翼版](../rounded-wings/)，下排是抬翼版。翼肩上移約 7 mm，翼長維持 108 mm，保留原貼合面。胸甲中央留低，兩側往上包覆，讓頸部俯仰時有空間。

The upper row shows the previous wings. The lower row shows the new 108 mm wings with raised shoulders and a removable cover below the neck. All three STEP files use millimetres in the trunk_base visual frame. The coloured markings are separate display surfaces in FreeCAD.

![CAD comparison in three views](comparison.png)

## 驗證範圍 / What was checked

| 檢查項目 / Check | 圓翼版 / Previous | 抬翼版 / Revised |
|---|---:|---:|
| 單翼實心體積 / Solid volume per wing | 36.86 cm³ | 33.11 cm³ |
| 單側髖俯仰有接觸的取樣數 / Hip pitch samples with contact per side | 7 / 37 | 0 / 37 |
| 每側組合髖角與步態有接觸的取樣數 / Combined hip and gait samples with contact per side | 0 / 31 | 0 / 31 |
| 電池直抽 80 mm 與翼間隙下界 / Minimum wing clearance bound for battery withdrawal | 10.67 mm | 10.67 mm |

單軸髖俯仰由 −90° 到 +90°，每 5° 取樣。胸甲另測頸俯仰 −90° 至 +60° 共 31 姿態，未檢出接觸。胸甲實心體積 9.13 cm³，加入後三件合計較前一對翼增加約 1.62 cm³。兩側黏貼台取樣間隙約 0.56–0.87 mm，建議保留拆卸方式，避免固定左右殼後無法維修。

Hip pitch was sampled at 5° intervals from −90° to +90°. The cover cleared all 31 separately tested neck positions from −90° to +60°. The 9.13 cm³ cover brings the combined solid volume about 1.62 cm³ above the previous wings alone. The pad gap ranges from 0.56 to 0.87 mm at sampled points. Retention, continuous motion, simultaneous joint extremes and physical fit remain unverified.

[Wing dimensions](wing_build.json) · [Wing tests](clearance.json) · [Cover tests](check.json) · [Earlier results](../rounded-wings/clearance.json)

![Breast cover and wing roots](front.png)

CAD revision by haolin. Derived from the [rounded base](../rounded-base/) and [rounded wings](../rounded-wings/). See [Pollen Robotics MicroDuck and community credits](../rev-b/) and [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
