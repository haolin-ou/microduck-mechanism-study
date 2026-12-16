# Duck shell fit and interference study

[English](README.en.md) | [Project README](README.md)

A bounded release of the duck costume/outer-shell fitting work: original fitting scripts, historical reports, and an independently runnable geometric checker test suite. The full Blender costume and original robot snapshots are not distributed. A traceable baseline shell-only STL export has now been added; it contains no embedded reference image or upstream robot CAD. This project is geometry/assembly analysis, **not a new gait policy or a physical added-weight test**.

![Historical ground penetration](figures/historical-floor-clearance.png)

This plot is newly rendered from the stored 22-pose foot report; it is not a new motion simulation or replacement video.

## Local work and evidence

The fitting scripts compare baseline and scaled/translated foot shells, transform them across recorded poses, and check robot/shell and shell/shell surface intersections. The final foot report contains zero robot/foot and mutual-foot crossing pairs across 22 stored poses, but the minimum foot height is **-10.772 mm**, meaning ground penetration in some poses. The broader saved delivery summary retains **216 shell/shell crossing records**, gaps and unvalidated manufacturing fit. A zero crossing count in one subset does not make the complete assembly clear.

The original geometry is described as 27 shell parts around a roughly 737 g prototype. Shell mass is explicitly unassigned/zero in the historical visualization. Do not describe this as a simulated payload or measured physical mass increase.

## Reproduce the new validated milestone

With Blender 4.5.4 LTS on PATH, from the repository root:

```console
blender --background --factory-startup --disable-autoexec --python-exit-code 1 --python model_editor/test_shell_collision.py
```

All **21 existing geometry regression tests passed**, none skipped. They cover synthetic geometry, not the missing original robot scene. The preserved checker supports triangle-surface interference, sampled clearance, attached-shell exclusions and input validation. Sampled clearances are upper bounds, not exact global minima; surface crossing is not a solid-volume containment test. `verification.json` records the test environment and the separate historical report consistency check.

The collision checker and tests were already preserved inside the earlier [Microduck project](https://github.com/haolin-ou/microduck-gait-lab). They are reused here to make this assembly study independently testable, not claimed as a newly developed algorithm. The new release scope is the fitting experiment, its failure evidence and actual Blender regression verification.

## What is missing

`feet_motion_check.py`, `feet_fitted_validate.py` and `check_integrated_fast.py` are archived original experimental scripts. They require unbundled snapshots, body transforms and fitted meshes; they cannot replay the complete shell experiment from this repository alone. The historical 116 MB snapshot archive is excluded pending mesh provenance review, not split into fake source commits. Packed reference artwork, original .blend assets, policy files and raw hardware video are excluded. Full-scene collision results have not been regenerated.

No continuous-motion collision guarantee, manufacturing clearance, actuator load test or hardware fit is established. The script/test pass and the failed historical ground-clearance result are separate facts.

## Provenance

`source-manifest.json` records source and published hashes. All selected original code/reports are unchanged except two private filesystem paths in `delivery-summary.json`, replaced with artifact basenames. Parent robot work derives from Pollen Robotics Microduck and the BAM actuator ecosystem; neither upstream hardware design nor pretrained policy is claimed as original work. No robot model or external artwork license is granted here. The original local files remain intact.

## Recovered baseline shell-only meshes

![Historical assembly preview](assets/plush-shell-export/preview-historical.png)

`assets/plush-shell-export/meshes` contains 24 original binary STL files (445,878 triangles, about 22.3 MB). They match the retained local `shark_duck_plush_v2/assembly/manifest.json` triangle counts. The local `export_shell.py` exports the project's plush shell geometry before separately importing prototype robot geometry; this selection includes only the listed shell STL files, not that upstream prototype. The historical preview is copied from the same assembly directory, not freshly rendered.

These are the **baseline 24-part export**, not the later 27-part wrapped/fitted scene in the historical delivery report. Do not combine their identities or claim the final 22-pose checks validate these standalone meshes. STL coordinates are local to the listed parent body, in metres as written by the original exporter; world-bound metadata in the original manifest is separately labelled millimetres. Individual STL files do not contain attachment transforms, colours or robot articulation, so opening them together is not a complete assembly reconstruction. No physical mass, watertightness or print readiness is asserted.

Run `python verify_mesh_assets.py` (standard-library Python 3.11) to verify hashes, binary STL lengths, triangle counts and finite coordinates. All 24 passed. `export-manifest.json` replaces the private source path with a basename and retains the source model hash. The costume follows a user-supplied reference; original concept/character authorship and blanket redistribution rights over reference artwork are not claimed. No reference artwork is embedded in these STL files.

## Additional recovered editable scenes

`recovered-scenes/` contains 6 Blender scenes recovered from the original portfolio archive. Open with Blender 4.5.4 LTS. All reopen after render-path cleanup and native compression; object, mesh, vertex, scene and action counts were retained. These are existing local design/geometry files, not a new physical validation. Any packed reference image removed during preparation is individually listed in `recovered-scenes/provenance.json`; no external linked libraries remain. Original archive entries and hashes are recorded.

The six files preserve foot, head, leg sleeve, neck sleeve variants and torso geometry studies. They are component scenes, not a complete articulated robot. Existing ground-penetration and interference failures still apply; opening a file does not establish mechanical fit or printability.

## Recovered later 27-part wrapped shell

`assets/wrapped-shell/` adds the later 27-part fitted shell export (20,685,468 mesh bytes; 413,664 triangles), separately from the earlier 24-part baseline above. Every selected mesh matches both its original preset-referenced asset and the corresponding `wrapped-meshes/<part-id>.stl` export byte for byte. The original `integrate_fit.py` shows these meshes being generated from local fitted shell surfaces, fur and added sleeves; it is preserved for provenance. No prototype robot CAD is included.

The portable `preset.json` preserves part names, attachment body names, dimensions, colors and reference transforms; only mesh paths and JSON formatting changed. STL coordinates remain in the attachment body's local frame, in metres. It is not a standalone articulated robot, and the archived integration script still requires the absent upstream runtime and intermediate datasets.

Run `python assets/wrapped-shell/verify.py` with standard-library Python 3.11. All 27 files passed hash, binary STL length, finite-coordinate and preset bounding-box checks on 2026-12-03. Stored centers and dimensions match mesh coordinates within 0.001 mm. This is a numerical consistency tolerance, not manufacturing precision. All shell part masses remain zero/unassigned and collision flags are disabled in the visual preset; it is not evidence of an added-weight test. The existing ground penetration and shell-interference failures are not resolved by recovering these files. No new fit simulation, watertightness, printability, hardware or strength validation is claimed.

## Complete historical inspection records and preparation scripts

![Stored shell inspection counts](figures/historical-crossing-records.png)

The three full JSON reports in `evidence/historical-shell-reports/` retain all pose and pair records. Across 22 poses each, the baseline, proportional and wrapped snapshots contain respectively 2,412, 1,994 and 216 crossing pair records. All three retain `crossing` status. These are per-pose records, not unique physical collisions. The model signatures differ, so this is a record of design iterations rather than a controlled benchmark. The wrapped snapshot still has 216 shell/shell crossings and does not establish a collision-free design.

The archive's 44 original Python preparation scripts are now preserved under `artifacts/shell-fit/`. `historical-tooling-manifest.json` records their unchanged hashes and the three report transformations: only private source/report paths and JSON formatting changed. Missing snapshots and upstream robot dependencies still prevent a complete replay; these scripts were parsed, not executed as a complete pipeline.

Run `python audit_shell_records.py` with Python 3.11 to verify all 47 hashes, parse the 44 source files, and independently recount the three reports. This passed on 2026-12-03, including finite pose coordinates and agreement with stored summaries. `historical-records-validation.json` preserves that result. To recreate the figure, install matplotlib 3.11.2 and run `python plot_shell_records.py`. The figure uses stored JSON values; no geometry simulation or hardware experiment was rerun for this addition.

## Detailed historical shell evidence

These recovered files extend the historical evidence archive. Their checks verify preserved artifacts; they do not establish new hardware, training or full-scene simulation results. Existing failures and reproduction limits remain applicable.

- [Component fit records](evidence/component-fit-records/README.md)
- [Inspection history and recorded failures](evidence/inspection-history/README.md)
- [Baseline assembly presets](assets/baseline-presets/README.md)
- [World-coordinate components in millimetres](assets/world-mm-components/README.md)

[Historical project gallery](evidence/historical-gallery/README.md) preserves original inspection and viewer screenshots with their evidence limits.

[Recovered historical notes and logs](evidence/recovered-notes/README.md) distinguishes original recorded claims from current validation.

[Native fitted-shell arrays](assets/native-shell-arrays/README.md) preserve numeric shell geometry in metres, with provenance and an offline NumPy audit.

[Historical shell pose subsets](evidence/shell-pose-subsets/README.md) preserve local shell arrays from nine inspection records; upstream robot arrays are omitted, so these subsets alone cannot reproduce collision checks.

[Historical construction arrays](assets/construction-arrays/README.md) preserve clearance cutters, shoe patches and envelope intermediates; check each file's units and validation limits.

[Editable shell scenes](assets/native-shell-scenes/README.md) are available as two native Blender files in the [verified release](https://github.com/haolin-ou/duck-shell-fit-study/releases/tag/shell-assembly-subsets-2026-12-04), with original source hashes and validation limits.
