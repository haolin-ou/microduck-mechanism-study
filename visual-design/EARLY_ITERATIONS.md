# Early visual design iterations

Six archived Python files and eight original rendered PNGs are preserved across `shark_duck_blender/` and `shark_duck_reference_v3/`. The 14 source assets total 13,427,764 bytes. Their source and published-copy hashes match exactly; `early-visual-manifest.json` records the archive entries. This recovers the source and previews associated with editable scenes already published in this repository and its Blender release.

These are appearance, material, hair and pose studies. Images named `small-step` show a posed leg/foot arrangement, not a dynamics result, learned gait, measured load capacity or hardware recording. Source/reference artwork is not included, and the original concept's authorship is not claimed.

## Archived render views

| Early version | Reference-v3 version |
|---|---|
| ![Early standing render](shark_duck_blender/output/standing-preview.png) | ![V3 standing preview](shark_duck_reference_v3/output/preview.png) |
| ![Early posed step](shark_duck_blender/output/small-step-preview.png) | ![V3 side preview](shark_duck_reference_v3/output/side-preview.png) |

Higher-resolution `standing.png` and `small-step.png` remain in each output directory. No new render was generated during recovery.

## Reproduce the recovery audit

With Python 3.11 and Pillow installed, run `python verify_early_visual.py` from the repository root. This checks all hashes, parses six Python files and fully decodes eight images. The audit passed during preparation. It does not import Blender, run the builders, verify the images against a fresh render, or establish a complete source-to-scene rebuild.

For editing, open the previously recovered early scene in `recovered-scenes/` or the reference-v3 native Blender file from the existing release in Blender 4.5.4 LTS with automatic Python execution disabled. Those published scene copies have packed reference pictures removed; this is documented in their separate provenance records.

The historical builders/verifiers remain unchanged. They expect project-relative `reference.png`, source/output scene files and a compatible Blender setup; some configure Cycles/OPTIX and can perform expensive rendering. The original v3 builder loads and packs the reference picture unconditionally, so the reference-less publication is **not a self-contained rebuild**. Historical verification code asserting `reference_packed=True` describes the old local scenes and does not validate the cleaned release copies. Do not run these historical verifiers as if they were the publication audit. Reference-art comparison images are excluded; no input artwork is substituted or generated to make an incomplete build appear reproducible.
