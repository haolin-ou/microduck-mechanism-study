# Microduck Simulation & Design Lab

[Design](visual-design/) · [Shell fit](shell-fit/) · [CAD](cad/) · [Editor](model_editor/README.en.md) · [Gait and payload](gait/) · [Bilingual overview](README.zh.md)

## Physical robot videos

| [Walking on carpet · 0:59 video](media/physical-tests/carpet-wide.mp4) | [Self-righting · 8 s replay](media/physical-tests/self-righting.gif) |
| :---: | :---: |
| <a href="media/physical-tests/carpet-wide.mp4"><img src="media/physical-tests/walk.gif" width="528" alt="Walking on carpet · 0:59 video"></a> | <a href="media/physical-tests/self-righting.gif"><img src="media/physical-tests/self-righting.gif" width="182" alt="Self-righting · 8 s replay"></a> |

In the right clip (0:05–0:13), Microduck rolls from its back onto its feet and steadies itself. No hands are visible supporting it. The recording does not show what triggered the maneuver.

| [Close-up and assisted reset (0:56)](media/physical-tests/carpet-close.mp4) | [Walking and turning on carpet (0:46)](media/physical-tests/carpet-turn.mp4) | [Short tabletop trial (0:08)](media/physical-tests/desktop.mp4) |
| :---: | :---: | :---: |
| [![Close-up and assisted reset (0:56)](media/physical-tests/carpet-close.gif)](media/physical-tests/carpet-close.mp4) | [![Walking and turning on carpet (0:46)](media/physical-tests/carpet-turn.gif)](media/physical-tests/carpet-turn.mp4) | [![Short tabletop trial (0:08)](media/physical-tests/desktop.gif)](media/physical-tests/desktop.mp4) |

Select the walking panorama or any of the three previews above for the original video with sound. Some show falls and manual resets. The footage does not establish the controller version or physical payload.

## English editor walkthrough

The screenshots below show the English desktop editor. [See all thirteen English screenshots](gallery/english/README.md) or [open the editor](model_editor/README.en.md).

| Structure and geometry | Accessory mass and contact | Appearance |
| --- | --- | --- |
| [![English geometry and gait controls](gallery/english/structure.png)](gallery/english/structure.png) | [![English accessory mass and collision controls](gallery/english/accessory-mass.png)](gallery/english/accessory-mass.png) | [![English color controls](gallery/english/appearance.png)](gallery/english/appearance.png) |

The Physics panel sets torso mass and local center-of-mass offsets of up to ±50 mm forward/back and up/down. Accessories can change model mass and inertia with collision disabled. The preview shows parameter inputs and a static model image.

## Field footage with Duck Remote 3.6

| Fall and manual reset | Leg incident |
| :---: | :---: |
| [![Robot tips over and is lifted by hand](media/field-36/fall.gif)](media/field-36/fall.mp4) | [![Later fall and leg inspection](media/field-36/leg.gif)](media/field-36/leg.mp4) |

[Leg check · 16 s](media/field-36/check.mp4) · [Driving with the phone · 23 s](media/field-36/drive.mp4) · [All four clips](media/field-36/) · [SharkDuck controls](https://github.com/haolin-ou/sharkduck)

These four clips show the operator’s first-person view. The [phone screen recording](https://github.com/haolin-ou/sharkduck/blob/main/demo/live.mp4) shows the same trial from the controller. The two recordings have separate timelines. The builder reports that a leg broke during a fall and was later reattached. Neither recording shows the subsequent post-repair test.

## Physical build and two separate simulations

| Physical prototype | Mouth payload | Costume replay |
| :---: | :---: | :---: |
| <a href="media/physical-prototype.jpg"><img src="media/physical-prototype.jpg" height="190" alt="White head shell and orange bill on the physical prototype"></a> | <a href="gait/experiments/mass-payload/"><img src="gait/experiments/mass-payload/evidence/holding-scene.png" height="190" alt="Simulated mouth payload"></a> | <a href="gait/experiments/costume-visual/"><img src="gait/media/costume-preview.gif" height="190" alt="Costume walking in MuJoCo"></a> |
| The head shell and bill are installed. Neck servos and leg linkages are visible. | A releasable weld holds a 20 g object. Physical capacity remains unmeasured. | The visual costume moves with the robot without adding mass or contact. |

## Can Microduck walk with a 20 g shell?

<p align="center"><a href="gait/experiments/gait-validation/replay/paired_seed_0_1x.gif"><img src="gait/experiments/gait-validation/replay/paired_seed_0_1x.gif" width="800" alt="MuJoCo replay of the stock robot on the left and the 20 g test shell on the right"></a></p>

**Both configurations passed all three baseline trials in MuJoCo.** The left side shows the stock robot. The right side adds a 20 g box shell with contact geometry and inertia. The V5 design below has a different shape.

[Report](gait/experiments/gait-validation/REPORT.en.md) · [Frames](gait/experiments/gait-validation/replay/contact_sheet_seed_0.png) · [Run the simulation](gait/experiments/gait-validation/README.en.md) · [CC BY-NC-SA 4.0](gait/experiments/gait-validation/THIRD_PARTY.md)

## From Blender concepts to shell fit

| [Plush concept](visual-design/) | [Assembly](shell-fit/assets/plush-shell-export/) | [Clearance](shell-fit/) |
| :---: | :---: | :---: |
| [![Shark hood concept](visual-design/shark_duck_final/output/standing.png)](visual-design/shark_duck_final/output/standing.png) | [![Historical assembly preview](shell-fit/assets/plush-shell-export/preview-historical.png)](shell-fit/assets/plush-shell-export/preview-historical.png) | [![Foot shell clearance across 22 poses](shell-fit/figures/historical-floor-clearance.png)](shell-fit/figures/historical-floor-clearance.png) |

The Blender concept at left is shown alongside an archived assembly and a clearance check. Across 22 saved poses, the foot shell reached 10.77 mm below ground. Fit remains unresolved. The 20 g walking trials above used a separate simplified shell.

[Design history](visual-design/EARLY_ITERATIONS.md) · [Original releases](https://github.com/haolin-ou/duck-visual-design-study/releases/tag/recovered-blender-scenes-2026-12-03) · [Intersection counts](shell-fit/figures/historical-crossing-records.png)

### MicroDuck V5 with folded wings

![V5 front, side and rear](cad/folded-wings-v5/fit.png)

[Download CAD and pose checks](cad/folded-wings-v5/)

The static CAD check detected contact in 62 of 171 extended poses.

## Starting with the shell attached

The top row shows heading feedback alone. The bottom row adds a 0.40 m/s command for the first second. Across seven stock and seven shell trials, the first qualifying foot lift occurred 0.40 s after command onset. Lateral drift generally increased. Select the image for the shell replay.

[![Heading feedback and one-second launch pulse, with left and right foot lifts](gait/experiments/gait-validation/replay/contact_sheet_seed_0_startup_shell.png)](gait/experiments/gait-validation/replay/paired_seed_0_1x_startup_shell.gif)

[Penguin gait](gait/experiments/penguin/) · [Experiment archive](gait/) · [Editor](model_editor/)

Use [model_editor](model_editor/) for editor development. The copy under gait/experiments/mass-payload is a frozen snapshot for historical checks. Run `python -B audit_evidence.py` at the repository root and `python -B tools/audit.py` inside `gait/`. For physics runs follow the [standalone validation guide](gait/experiments/gait-validation/).

[Curved-leg Walking Lab](https://github.com/haolin-ou/curved-leg-walking-lab) explores a different leg joint layout in MuJoCo.

## Raised wings and removable breast cover

[Download the assembly, three STEP parts and test results](cad/raised-wings/)

The lower row shows the revision. No wing–leg contact was detected at the 37 sampled hip pitch angles per side.

![Previous and revised MicroDuck CAD](cad/raised-wings/comparison.png)

## Rounded wings

[Download the FreeCAD assembly, wing parts and optional tail revisions](cad/rounded-wings/)

Previous wings above, revised wings below. High hip pitch still causes contact in CAD.

![MicroDuck wing comparison](cad/rounded-wings/MicroDuck.png)

## Rounded base CAD

The base model has no wings or tail. [Download the FreeCAD assembly and five STEP shell parts](cad/rounded-base/).

| Front three-quarter view | Side profile |
| --- | --- |
| ![Rounded base assembly](cad/rounded-base/base.png) | ![Base side profile](cad/rounded-base/base-side.png) |

## Simulation editor

[English editor launch guide](model_editor/README.en.md) · [English screenshot gallery](gallery/english/README.md)

The English editor opens independently of the original Chinese interface. Preview mode exposes the parameter controls and JSON presets with a static historical robot image. Live walking and physics require the complete external simulation runtime described in the launch guide.

| Mass and center of mass | Gait and payload |
| --- | --- |
| [![English physics panel with torso mass and COM settings](gallery/english/mass-and-center-of-mass.png)](gallery/english/mass-and-center-of-mass.png) | [![English grasp panel with payload mass and target speed](gallery/english/gait-and-payload.png)](gallery/english/gait-and-payload.png) |

## Rev B modular maintenance CAD draft


[Download the FreeCAD and STEP parts, assembly guide and community references](cad/rev-b/). The 36 maintenance-module instances fit around the original MicroDuck joint layout in the source zero pose. The images below show the CAD design. Printing and motion tests are still pending.

![Rev B in its static reference assembly](cad/rev-b/views/assembly.png)


**Static assembly.** Gold shows the maintenance modules. Grey shows the retained reference hardware. The downloadable assembly STEP contains the maintenance modules. [Assembly guide](cad/rev-b/ASSEMBLY_SEQUENCE.md)

| Head service parts | Trunk and board carriers |
|---|---|
| [![Head shell, front frame and camera cartridge in an exploded view](cad/rev-b/views/head.png)](cad/rev-b/head/) | [![Trunk with displaced side covers and board guards](cad/rev-b/views/trunk.png)](cad/rev-b/trunk/) |
| The roof lifts away to expose the camera bridge and speaker cradle. | The side covers and front guards are offset to show how the carriers sit in the frame. |

A recovered mechanical-redesign experiment and reproducible **offline evidence audit**. The full robot simulation is incomplete because generated scene/mesh files and final dynamics reports are missing. This release preserves that limitation rather than presenting the original README's historical successes as newly reproduced results.

## Simulation editor: visual walkthrough

### Animated explanation of the experiment controls

![Kinematic sketch of stepping, a mouth payload and a torso COM offset; not a physics simulation](media/motion-illustration.gif)

**New explanatory animation, not recovered footage or a physics simulation.** All three panels use the same authored in-place leg motion. The 20 g value comes from the saved mouth-grasp preset; the +5 mm forward / −4 mm vertical torso COM example comes from an archived test. Geometry and motion are schematic, not the Microduck mesh or its policy. The pink marker represents a torso COM setting, not whole-robot COM. This does not show that either modification preserves stable walking.

The loop is 3.84 seconds, 48 frames, 900 × 450 pixels, approximately 601 KiB. Regenerate with `python tools/render_motion_illustration.py` in an environment containing NumPy, Matplotlib and Pillow. [Generator](tools/render_motion_illustration.py) · [Source hashes and frame validation](media/motion-illustration.json).

### Mouth payload: ready and holding

| Ready: object on its support | Holding: object at the mouth |
| --- | --- |
| [![English grasp settings beside the original ready frame](gallery/english/payload-ready.png)](gallery/english/payload-ready.png) | [![English grasp settings beside the original holding frame](gallery/english/payload-holding.png)](gallery/english/payload-holding.png) |

The English editor displays the preserved robot viewport alongside the matching settings: a **20 g / 18 mm** object, a **−30°** neck command and **0.34 m/s** target speed. The holding image comes from the historical head-motion frame at 7.0 s. The grasp used an ideal releasable weld. The saved frames show grasp states only. [Ready and holding image links](gallery/README.md#20-g-object-ready-state).

### Servo presets

| SC0017-C001 | SC0018-C001 |
| --- | --- |
| [![SC0017 selected in the English servo panel](gallery/english/servo-sc0017.png)](gallery/english/servo-sc0017.png) | [![SC0018 selected in the English servo panel](gallery/english/servo-sc0018.png)](gallery/english/servo-sc0018.png) |

The editor accepts simulated mass, torque, speed and gain per joint. The [archived preset comparison](evidence/editor-history/editor-feetech/comparison.json) reports estimated model masses of **733.04 g** and **758.24 g** with identical reported dimensions.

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

## Editor screenshots

The [English gallery](gallery/english/README.md) covers geometry, color, accessory placement and mass, servos, and payload settings. The [legacy image links](gallery/README.md) also open English screenshots. The payload images show archived simulation frames within the English editor.

## Historical editor deployment evidence

These recovered files extend the historical evidence archive. Their checks verify preserved artifacts; they do not establish new hardware, training or full-scene simulation results. Existing failures and reproduction limits remain applicable.

- [Editor layout and deployment records](evidence/editor-history/README.md)
