# Microduck mechanism study

A recovered mechanical-redesign experiment and reproducible **offline evidence audit**. The full robot simulation is incomplete because generated scene/mesh files and final dynamics reports are missing. This release preserves that limitation rather than presenting the original README's historical successes as newly reproduced results.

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

The original source expects `D:/Microduck/designs/mechanical_robot/scene.xml`, generated meshes/manifests, upstream vendor CAD, sibling `reference_robot` code and pretrained policy/BAM dependencies. Those are **not bundled**. Do not expect `run.py`, `build_model.py` or the original simulator tests to run from this repository alone. Source AST checks establish syntax only. No simulation, hardware actuation or training was run for this release.

## Upstream and version boundaries

The parent project's retained records identify [Pollen Robotics microduck_rl](https://github.com/pollen-robotics/microduck_rl) at `cb70b792312d559a4da09064d92009079671815f` and [Rhoban BAM](https://github.com/Rhoban/bam) at `62bd8ce12154340be97e06f7f41a0ca8f116d967`. These are historical parent-project pins, not proof that this mechanical snapshot matches those versions exactly. The saved static model SHA-256 is `ec18d52f8ce09b845775400343ffc2480d7c546c846ea691e4ca4066d1eb75ef`; the configuration's regression-source SHA-256 is `6c3f32b4132dd33dc353b09700bb7de280709d25794b27d528c3938c8ffd04d7`.

Preserve upstream authorship and licensing when restoring the external dependencies. This release redistributes no pretrained policy, upstream CAD binary or reference artwork, and grants no license to those assets. No retained local Git history establishes an exact upstream-to-local patch series. Original local files were copied unchanged; `source-manifest.json` provides content hashes. The physical duck video belongs to a separate pretrained-policy hardware test and is not included or substituted here.
