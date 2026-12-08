# Microduck mechanism study

[English README](README.en.md) · [English editor launch guide](model_editor/README.en.md) · [Six English interface screenshots](gallery/english/README.md)

The English editor opens independently of the original Chinese interface. Preview mode exposes the parameter controls and JSON presets with a static historical robot image. Live walking and physics require the complete external simulation runtime described in the launch guide.

| Mass and center of mass | Gait and payload |
| --- | --- |
| [![English physics panel with torso mass and COM settings](gallery/english/mass-and-center-of-mass.png)](gallery/english/mass-and-center-of-mass.png) | [![English grasp panel with payload mass and target speed](gallery/english/gait-and-payload.png)](gallery/english/gait-and-payload.png) |

## Rev B 維修模組草案 · Modular maintenance CAD draft

這一版將頭部、軀幹、頸部和腿部的維修件拆成獨立零件。請從[繁體中文說明與開源社群參考資料](cad/rev-b/#zh)下載模型。下圖為零位 CAD 裝配與分解視圖，列印及實機測試仍待完成。

[Download the FreeCAD and STEP parts, assembly guide and community references](cad/rev-b/). The 36 maintenance-module instances fit around the original MicroDuck joint layout in the source zero pose. The images below show the CAD design. Printing and motion tests are still pending.

![Rev B in its static reference assembly](cad/rev-b/views/assembly.png)

金色為維修模組，灰色為參考硬體。下方兩圖分別展示頭部檢修件與軀幹板卡托架。

**Static assembly.** Gold shows the maintenance modules. Grey shows the retained reference hardware. The downloadable assembly STEP contains the maintenance modules. [Assembly guide](cad/rev-b/ASSEMBLY_SEQUENCE.md)

| 頭部檢修件 · Head service parts | 軀幹與板卡托架 · Trunk and board carriers |
|---|---|
| [![Head shell, front frame and camera cartridge in an exploded view](cad/rev-b/views/head.png)](cad/rev-b/head/) | [![Trunk with displaced side covers and board guards](cad/rev-b/views/trunk.png)](cad/rev-b/trunk/) |
| The roof lifts away to expose the camera bridge and speaker cradle. | The side covers and front guards are offset to show how the carriers sit in the frame. |

A recovered mechanical-redesign experiment and reproducible **offline evidence audit**. The full robot simulation is incomplete because generated scene/mesh files and final dynamics reports are missing. This release preserves that limitation rather than presenting the original README's historical successes as newly reproduced results.

## Simulation editor: visual walkthrough

### Animated explanation of the experiment controls

![Kinematic sketch of stepping, a mouth payload and a torso COM offset; not a physics simulation](media/motion-illustration.gif)

**New explanatory animation, not recovered footage or a physics simulation.** All three panels use the same authored in-place leg motion. The 20 g value comes from the saved mouth-grasp preset; the +5 mm forward / −4 mm vertical torso COM example comes from an archived test. Geometry and motion are schematic, not the Microduck mesh or its policy. The pink marker represents a torso COM setting, not whole-robot COM. This does not show that either modification preserves stable walking.

The loop is 3.84 seconds, 48 frames, 900 × 450 pixels, approximately 601 KiB. Regenerate with `python tools/render_motion_illustration.py` in an environment containing NumPy, Matplotlib and Pillow. [Generator](tools/render_motion_illustration.py) · [Source hashes and frame validation](media/motion-illustration.json).

These five original screenshots show the recovered Microduck model editor, a related experiment preserved alongside the mechanical redesign. They are historical interface states, not new captures or proof of the redesigned robot's performance. [All nine screenshots and original-file hashes](gallery/README.md).

### Structure and mass-distribution controls

![Original structure editor with the simulated Microduck](gallery/editor-layout.png)

The editor exposes leg, torso, head and foot dimensions. Its [model transformation code](model_editor/model.py) also implements torso mass scaling and local center-of-mass shifts of up to ±50 mm in the forward/upward axes. The pictured structure tab does not display a shifted center of mass; no matched stability comparison is available. Changing a parameter is an experiment input, not evidence that walking improves.

### Adding physical accessories

![Accessory weight, shell thickness and collision controls](gallery/editor-parts-physics-layout.png)

The selected shell shows **20 g**, **2 mm** thickness and enabled collision. The editor reports approximately **777 g** total model mass in this saved state. Accessories affect mass and inertia even when collision is disabled. This physical-accessory experiment is distinct from the massless visual costume in the gait repository.

### Mouth payload: ready and holding states

| Ready: object on support | Holding: object at mouth |
|---|---|
| ![20 g object ready on its support](gallery/ready.png) | ![20 g object in a simulated holding state](gallery/holding.png) |

The interface shows a **20 g / 18 mm** object, a **−30°** neck command and a requested walking speed of **0.34 m/s**. The holding frame is labelled as a head-motion action at 7.0 s; it is not a walking sequence. Grasping uses an ideal releasable weld. These two saved states do not establish carrying capacity, sustained walking or realistic jaw friction.

### Servo configuration

![SC0017 servo parameter selection in the original editor](gallery/sc0017.png)

Mass, torque, speed and gain can be configured per joint. The stored [two-preset comparison](evidence/editor-history/editor-feetech/comparison.json) reports estimated model masses of **733.04 g** and **758.24 g** with identical reported dimensions. These are model configurations, not measured hardware specifications or a walking-performance comparison.

### Walking footage: evidence still missing for this experiment

No matching walking recording for this editor/mechanical redesign was recovered. The generated scene, final motion report and runtime dependencies are also incomplete, so a new faithful replay cannot currently be captured from this publication. The images above are not assembled into a fake walking animation.

Actual historical motion from separate projects is available in [Microduck Gait Lab's costume simulation](https://github.com/haolin-ou/microduck-gait-lab#recorded-simulation-motion) and [Curved Leg Walking Lab](https://github.com/haolin-ou/curved-leg-walking-lab). Those recordings do **not** demonstrate this project's shifted center of mass or added-payload performance.

## Recorded mechanical layout changes

![Recorded joint layout changes](figures/joint-layout-changes.png)

The chart is derived from the ten joint changes in the saved static report. It is a report visualization, not a new simulation or hardware image.

## Local work visible in the source

The configuration changes thigh/shin lengths to 54/52 mm, neck axis spacing to 28 mm, and several hip/head offsets. `build_model.py` builds structural parts around referenced upstream hardware CAD. `runtime.py` adapts an existing controller, adding configured folding targets and opposite ankle corrections based on trunk pitch and pitch rate. The local code also contains load, clearance, rollout, recovery and static-review checks. This is mechanical adaptation and deployment experimentation, not evidence of training a new policy. Authorship is limited to the retained local changes; upstream hardware and policies are not claimed as original work.

## Reproduce the included milestone

With Python 3.11, no third-party dependencies are needed:

```console
python audit_evidence.py
```

The audit verifies all 21 preserved source/configuration/report hashes, parses 17 Python files, checks stored mass accounting, 14 finite joint targets and 19 saved 21-coordinate pose samples. The report records 111 historical solid-overlap entries; zero exceed 10 mm³ in the selected hardware/moving-body category. This is **not** a fresh collision calculation or a proof of clearance. Same-body intersections may be intentional, and tolerances/fasteners remain unvalidated.

`audit-result.json` records the bounded check. The model mass is an estimate (749.3 g), not a measured build weight or a payload test. Stored static and regression source hashes differ; these evidence sets must not be treated as one verified model revision.

## Historical failures and missing evidence

The preserved `mechanical_robot/README.md` reports a failed full forward-roll-and-recovery trial: approximately 77.9 degrees of forward rotation, not a complete roll. It says 20 disturbed-roll trials were not run. It also reports historical standing/walking/folding successes, but their referenced `final_motion.json` and `trajectory_clearance.json` are absent here, so those claims are not independently revalidated.

The original source expects `D:/Microduck/designs/mechanical_robot/scene.xml`, generated meshes/manifests, upstream vendor CAD, pretrained policy/BAM dependencies. Those are **not bundled**. The sibling `reference_robot` source has now been recovered separately below; its generated scene and policy files remain missing. Do not expect `run.py`, `build_model.py` or the original simulator tests to run from this repository alone. Source AST checks establish syntax only. No simulation, hardware actuation or training was run for this release.

## Upstream and version boundaries

The parent project's retained records identify [Pollen Robotics microduck_rl](https://github.com/pollen-robotics/microduck_rl) at `cb70b792312d559a4da09064d92009079671815f` and [Rhoban BAM](https://github.com/Rhoban/bam) at `62bd8ce12154340be97e06f7f41a0ca8f116d967`. These are historical parent-project pins, not proof that this mechanical snapshot matches those versions exactly. The saved static model SHA-256 is `ec18d52f8ce09b845775400343ffc2480d7c546c846ea691e4ca4066d1eb75ef`; the configuration's regression-source SHA-256 is `6c3f32b4132dd33dc353b09700bb7de280709d25794b27d528c3938c8ffd04d7`.

Preserve upstream authorship and licensing when restoring the external dependencies. The recovered simulation snapshot redistributes no pretrained policy, upstream CAD binary or reference artwork, and grants no license to those assets. No retained local Git history establishes an exact upstream-to-local patch series. Original local files were copied unchanged; `source-manifest.json` provides content hashes. The physical duck video belongs to a separate pretrained-policy hardware test and is not included or substituted here.

## Recovered predecessor: original-hardware shell experiment

`reference_robot/` preserves 32 source, design and measurement records from the preceding original-hardware experiment. This is a separate model revision from the mechanical redesign above. Its source retains the original 14 motors and policy interface while adding shell geometry, mass/inertia accounting, heading-command feedback, folding targets and sampled CAD-intersection checks. It reuses the upstream pretrained ONNX policy; no new policy training is claimed. The historical source identifies the policy revision as `1b56c396825c052a4e26e95cf2b8d8298af9e9b4`. Policy binaries, upstream CAD and original reference artwork are not redistributed.

Run `python audit_reference_snapshot.py` with standard-library Python 3.11. The audit verifies all 32 published hashes, parses 11 Python files, reads the JSON records and checks two 26-sample final clearance reports against their recorded pair intersections. The audit passed on 2026-12-03; the result is retained in `reference-audit-result.json`. It recomputes record consistency, not CAD Boolean geometry or dynamics.

Both final clearance reports identify model SHA-256 `1ba01f4ce38507b6f79cb2935f7fcc9e772e0d80521fa22c50bd46deca3a11fd` and estimated mass 705.6335 g. The fold report contains 26 passing samples; the roll report has one failing sample at 0.4 s, with **157.4243 mm3** head-shell / XL330 intersection. Neither sampled clearance nor this estimated mass is a physical test. The historical notes reject the final rolling trial and explicitly say the older 710.7 g model's 14/20 result does not apply.

Generated `robot.xml`, full final dynamics/trajectory files, policy provenance JSON, hardware recording and referenced motion GIFs remain unavailable. Historical walking and dynamics claims in the original notes have not been reproduced here. Original `D:/Microduck` paths document expected dependencies; the simulator entry points still cannot run from this publication alone. Two private workstation path prefixes were replaced with relative paths, as recorded by `reference_robot/source-manifest.json`; all other source content is retained. No substitute footage has been added.

## Recovered model editor and independent regression subset

`model_editor/` contains 44 unchanged local source/preset files, including 38 Python files, for parameter editing, colors, accessory construction, shell transforms, servo settings and experimental grasp controls. `editor-source-manifest.json` records their original archive hashes. These are local application/geometry changes around the upstream robot ecosystem, not a new learned policy. The original editor README is a historical workspace document; only the following bounded subset was revalidated for this publication.

```console
python -m pip install -r editor-test-requirements.txt
python verify_editor_subset.py
```

All **25 explicitly selected original tests passed**, with zero failures, errors or skips on 2026-12-03. They use temporary presets and synthetic MuJoCo geometry to check parameter rejection, preset round trips, accessory mass/inertia, collision-disabled mass preservation, STL scaling/units and shell coordinate/reference handling. The runner also verifies all 44 source hashes. Exact selected test names and package versions are in `editor-validation.json`.

The other recovered tests are preserved but were not run: many require the absent `D:/Microduck` vendor CAD/runtime/policy setup, an original saved assembly or an interactive GUI. The tests above do not establish physical payload capacity, motor specifications, controller robustness or real hardware performance. Editor settings for total mass and servo mass are simulation inputs, not measured added-weight results. Full-robot dynamics, interface behavior and grasp control remain unverified in this release.

## Historical editor screenshots

The [nine-image gallery](gallery/README.md) preserves original interface screenshots showing geometry, color, accessory mass, servo settings and a 20 g simulated holding state. All nine PNGs decoded successfully and their source/published SHA-256 values match. These are historical UI evidence, not new GUI or hardware validation; displayed parameters and a single holding frame do not establish physical payload capacity or sustained walking.

## Historical editor deployment evidence

These recovered files extend the historical evidence archive. Their checks verify preserved artifacts; they do not establish new hardware, training or full-scene simulation results. Existing failures and reproduction limits remain applicable.

- [Editor layout and deployment records](evidence/editor-history/README.md)
