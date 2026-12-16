# Duck and robot visual design studies

[English](README.en.md) | [Project README](README.md)

Recovered Blender design iterations: chick exterior, shark-hat plush styling and curved-leg robot concept geometry. These are existing project renders and procedural source scripts, not newly generated evidence. They are visual modelling and pose studies, **not hardware demonstrations or independently validated walking/rolling**.

## Selected existing renders

### Chick exterior
![Chick exterior](blender_chick/output/chick-with-shark-hat.png)

### Curved-leg mechanism concept
![Three poses](blender_concept/output/comparison.png)

The concept explores standing, crouching and folded poses. Internal motors are approximate design placeholders; hidden/backside structure was interpretive work based on a supplied perspective reference, not a verified replica.

### Plush iteration
![Plush version](shark_duck_plush_v2/output/standing.png)

### Refined render
![Refined version](shark_duck_final/output/standing.png)

These two still poses do not constitute a motion test. Fur curves, materials, scene composition and pose scripting are visible in the local source. No reinforcement-learning or physical load result is claimed.

## Source and reproduction limits

Scripts are retained per original project folder. `source-manifest.json` records original/published hashes and any path sanitization. Some scripts expect source .blend files from earlier iterations or reference images that are not included. This release does not claim end-to-end reconstruction. The original project used Blender 4.5.x; all included Python files parse and all PNG files decode, but builds and expensive renders were not rerun for this release.

The design work followed user-supplied visual references. The original reference artists and licensing were not retained in these folders; no claim of original character/concept authorship or blanket asset license is made. Reference-image files and packed reference imagery are not redistributed here. Included images are project-produced render outputs; they are not the original reference pictures. Missing source .blend files, backup files, unrelated projects and private paths are excluded.

## Inspect the release offline

Run `python verify_assets.py` with Python 3.11 and Pillow to verify manifest hashes, Python syntax and PNG decoding. This verifies the integrity of the recovered files, not design fitness or physics. The source originals remain unchanged.

For separately validated motion and assembly evidence, see [curved-leg walking](https://github.com/haolin-ou/curved-leg-walking-lab) and [shell fitting](https://github.com/haolin-ou/duck-shell-fit-study).

## Recovered editable concept files

`models/curved_robot.blend` and `models/robot.glb` were recovered from the original project archive. The Blender scene reopened successfully after making render paths relative and saving with native compression; 1,638 objects, 2 scenes and 11 actions were retained. This is a posed visual concept, not physics validation. The GLB container and its local resource references were checked. See `models/provenance.json` for source/published hashes. No packed reference image or linked external library was found in this Blender scene. Open with Blender 4.5.4 LTS; expensive rendering is optional.

## Additional recovered editable scenes

`recovered-scenes/` contains 2 Blender scenes recovered from the original portfolio archive. Open with Blender 4.5.4 LTS. All reopen after render-path cleanup and native compression; object, mesh, vertex, scene and action counts were retained. These are existing local design/geometry files, not a new physical validation. Any packed reference image removed during preparation is individually listed in `recovered-scenes/provenance.json`; no external linked libraries remain. Original archive entries and hashes are recorded.

The chick exterior and early shark-duck scene are editable visual designs. The original reference-picture datablock was removed from the early shark-duck copy; its mesh data and pose animation remain. These are not physics or hardware footage.

## Larger editable design iterations

The recovered set contains six native Blender files, totaling 516,415,104 bytes. They are published as [release attachments](https://github.com/haolin-ou/duck-visual-design-study/releases/tag/recovered-blender-scenes-2026-12-03). Download the desired `.blend` directly; these are not ZIP backups. The iterations cover final, plush v2, rebuild v4, reference v3, and two studio scenes. Open with Blender 4.5.4 LTS with automatic Python execution disabled.

[Provenance and SHA-256 hashes](release-assets/large-scenes-provenance.json) record the original archive paths and the prepared copies. Packed reference pictures were removed, render paths made relative, and native compression enabled. Each file was reopened and object, mesh, vertex, scene and action counts matched before/after. This validates recovery and scene integrity only; expensive rendering, new physics runs and hardware testing were not performed. Two combined robot assembly scenes remain excluded pending provenance review of their embedded robot geometry.

The release remains marked as a prerelease while uploads are incomplete. For interrupted large transfers, the manually dispatched `Assemble recovered release models` workflow checks temporary parts and full-file SHA-256 hashes on a standard public-repository runner, restores native files and removes the transport parts only after all six native files verify. It has no schedule and uses no Actions artifact or cache storage. This is publication tooling, not a robotics experiment. Run `python tools/test_assemble_release.py` for local corruption, path and overwrite checks.

## Early visual iterations and build records

These recovered files extend the historical evidence archive. Their checks verify preserved artifacts; they do not establish new hardware, training or full-scene simulation results. Existing failures and reproduction limits remain applicable.

- [Early visual iterations](EARLY_ITERATIONS.md)
- [Historical build records and failures](historical-build-records/README.md)

[Recovered historical notes and logs](evidence/recovered-notes/README.md) distinguishes original recorded claims from current validation.
