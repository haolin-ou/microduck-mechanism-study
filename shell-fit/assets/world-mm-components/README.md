# World-coordinate component exports

These 21 original binary STL files preserve intermediate fitted shell solids: six foot components, ten head components, three torso components and two leg sleeves. They total 13,853,664 bytes and 277,038 triangles. All source bytes are unchanged.

**Units are millimetres, in world coordinates at the historical reference pose.** They are not in the attachment body's local frame. This differs from the metre-based local-coordinate meshes elsewhere in this repository. STL does not encode units, materials, articulated joints, mass or attachment transforms; do not combine these files with the other exports as if their coordinate systems were interchangeable.

The archived `feet_boolean.py`, `head_apply_boolean.py`, `torso_joint_boolean.py` and `leg_sleeves_build.py` select shell surfaces or create sleeve geometry, apply clearance boolean operations and write these STL files. The selection contains those shell outputs, not the robot clearance cutters or upstream robot CAD. Original source references are in the component reports and `manifest.json`.

The source reports `feet_fitted.json`, `head_final_meshes.json`, `torso_final_meshes.json` and `leg_sleeves.json` are preserved under `evidence/component-fit-records/`. All 21 triangle counts match them; coordinate bounds agree within 0.001 mm (largest observed difference about 0.000013 mm). This is a numerical serialization check, not a manufacturing tolerance. Binary length, hashes and finite normal/vertex coordinates also passed.

Run `python verify.py` with standard-library Python 3.11 from this directory. It repeats the checks against the preserved component reports without running Blender. Intermediate export identity is established; full-scene geometry, watertightness, physical fit, contact behavior, printing, strength and added-weight behavior were not revalidated. The historical ground-penetration and shell-interference failures remain. No new training, render or hardware test was performed.
