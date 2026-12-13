# MicroDuck 圓翼版 · Rounded wings

[下載無尾整機 · FreeCAD assembly](https://media.githubusercontent.com/media/haolin-ou/microduck-mechanism-study/main/cad/rounded-wings/MicroDuck_FullDuckWings_NoTail.FCStd) · [左翼 · Left STEP](WingLeft.step) · [右翼 · Right STEP](WingRight.step)

保留 108 mm 翼長與原貼合面，收圓翼尖、柔化羽紋並加大青綠色翼鏡。整機含頭頂小辮子和可隱藏的翼鏡。STEP 為毫米單位的實心外形，使用機身 trunk_base 座標，翼鏡是整機中的獨立顯示面。

The 108 mm folded wings retain their mounting pads. The tips are rounder, the feather relief is softer and the teal markings are larger. The FreeCAD assembly includes the crest and separate marking surfaces. STEP solids use the trunk_base frame in millimetres.

![Previous wing at left and revision at right](Wings.png)
![Previous assembly above, revised assembly below](MicroDuck.png)

## 裝配檢查 · Fit checks

| 項目 / Measure | 原版 / Previous | 圓翼版 / Revised |
|---|---:|---:|
| 單翼側投影 / Side area per wing | 2,952 mm² | 3,108 mm² |
| 單翼實心體積 / Solid volume | 34.71 cm³ | 36.86 cm³ |
| 電池沿 +Y 抽出 80 mm 的間隙下界 / Battery sweep lower bound | 12.40 mm | 10.67 mm |
| 左右髖俯仰首次檢出接觸 / First sampled pitch contact, left and right | +60°, −60° | +60°, −60° |

每側 27 組髖角和 4 組步態樣本均未檢出翼腿相交。單軸每 5° 取樣，極限姿態仍有干涉。尚未實機驗證。

No wing–leg intersections were detected in 27 combined hip poses and four gait samples per side. The 5° single-axis sweep still shows contact at high pitch. At the affected 90° extremes the revised wings contact seven components per side, up from six left and five right. Discrete CAD checks do not establish a continuous operating range or physical fit.

[Previous checks](previous-clearance.json) · [Revised checks](clearance.json) · [Projection](projection.json) · [Dimensions and pad samples](wing_build.json)

## 獨立尾羽研究 · Optional tail study

[托架 · Carrier](ServoCartridge.step) · [尾羽轉盤 · Rotor](TailRotor.step) · [Checks](verification.json)

尾羽未裝入上方整機。沿用原貼合座，軸心後移 34 mm。原頭殼在頸 +15°、頭 −15° 時，尾擺 ±25° 的計算淨距下界為 1.31 mm。更大姿態、托架承載及配重仍待驗證。

Only the two redesigned parts are included. The axis moves 34 mm aft. With the reference head at neck +15° and head −15°, the estimated clearance lower bound across ±25° tail swing is 1.31 mm. Separation was inconclusive at +30°/−30°. Check bracket loading, balance and wiring before use. The [HS-40](https://www.hiteccs.com/actuators/product-details/HS-40) manufacturer assembly is excluded.

## 來源 · Sources

Based on the [rounded base](../rounded-base/) with Pollen Robotics MicroDuck geometry, community Feetech adaptations and Rev B neck parts. See [credits and applicable terms](../rev-b/) and [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Wing anatomy reference: [USFWS](https://www.fws.gov/harvestsurvey/wingID). CAD revision by haolin.
