# Baseline and proportional shell configurations

Four recovered configuration records reference the existing 24-part `../plush-shell-export/meshes/` collection. All 96 source-to-mesh mappings were verified byte for byte against those already published files. No mesh is duplicated here. Only `mesh_file` paths and JSON formatting changed; names, positions, dimensions, colors, attachment bodies, reference transforms and numeric parameters remain intact.

`shark-shell.json` is the base preset; `shark-shell-reference.json` retains reference-region metadata; `shark-shell-inspection.json` retains the proportional inspection settings; `parts.json` is the original part list. They describe historical variants of the 24-part shell, not the later 27-part fitted export. All four files retain zero/unassigned shell mass and disabled collision flags for these parts, so they do not establish added-weight or contact behavior.

The corresponding inspection records still report crossings. In particular, changing scale or restoring attachment metadata is not proof of clearance, printability or hardware fit. The full robot/editor runtime and upstream geometry are not included; these files can be inspected as portable configurations but are not a standalone articulated simulation.

Run `python verify.py` from this folder after placing it beside the existing shell export. Python 3.11's standard library suffices. It verifies configuration hashes, part IDs, mapped mesh hashes, relative paths, mass and collision flags. During local staging the same check used `--mesh-root` to point at the already published checkout's mesh directory. Source and prepared hashes and every mesh mapping are recorded in `provenance.json`.
