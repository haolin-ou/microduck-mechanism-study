# Editable historical shell assembly subsets

Two native Blender files are available in the verified public release. They preserve the historical shell arrangement and attachment frames while removing the upstream robot mesh objects and packed reference artwork. Download them from the [native shell scene release](https://github.com/haolin-ou/duck-shell-fit-study/releases/tag/shell-assembly-subsets-2026-12-04). Remote asset sizes and SHA-256 digests were verified against the local files.

| File | Bytes | Preserved objects |
|---|---:|---:|
| `microduck_shell_wrapped-shell-only.blend` | 73,858,122 | 166 |
| `microduck_with_shark_shell-shell-only.blend` | 68,053,023 | 144 |

The wrapped scene retains the fitted shell and sleeve additions; the other scene retains the earlier shell assembly layout. Their source models were fitted around Pollen Robotics Microduck. Upstream robot geometry, policy and hardware design are not personal contributions. Existing attribution and rights limitations still apply to the derived shell fitting; no unrestricted asset license is granted here.

## Open and inspect

Use Blender 4.5.4 LTS, the version used for recovery checks. Open the downloaded `.blend` with automatic Python script execution disabled. The collection names identify the body, face, wings, feet, shark hat and fitted components. Empty attachment frames preserve the historical hierarchy; the robot itself has deliberately been removed. Hair remains editable and may be hidden in the viewport if interaction is slow. Opening the file does not require rendering.

This is a static visual/assembly inspection milestone. No complete robot controller, trained policy, working gait, mass/contact calibration, cloth simulation or hardware test is supplied. The original shell interference failures remain unresolved. The appearance does not prove successful fit or real payload capacity.

## Changes and verification

Each source scene lost 70 upstream robot mesh objects, their unused mesh datablocks, the packed reference image and stale render-result image. Original embedded delivery text was replaced with a publication-scope note. Render destinations were made relative; automatic text-module execution is disabled. The original source files remain unchanged locally.

After saving and reopening each copy, retained object names and parents, world transforms rounded to six decimals, mesh coordinate/topology hashes and native hair-position hashes matched the pre-removal scene. No rendering or dynamics was run. The audit found no images, linked libraries, external asset paths, cache files, movie clips, sounds or executable text modules. It checked 311 and 267 custom properties respectively and found no matching workstation-path or credential markers. This scoped inspection is recorded in `dependency-audit.json`; source and output hashes are in `provenance.json`.

Blender exited successfully. The environment could not create its usual temporary session directory, and shutdown reported two tiny unfreed blocks totalling 0.000015 MB. These warnings are retained as limitations; no claim is made that the underlying Blender warnings were fixed.

## Verified downloads

- [microduck_shell_wrapped-shell-only.blend](https://github.com/haolin-ou/duck-shell-fit-study/releases/download/shell-assembly-subsets-2026-12-04/microduck_shell_wrapped-shell-only.blend) — 73858122 bytes; `sha256:286824b9269fc1873a5c9c6f5fc543a8d851c4c7131dd5522c46699e60680fa2`.
- [microduck_with_shark_shell-shell-only.blend](https://github.com/haolin-ou/duck-shell-fit-study/releases/download/shell-assembly-subsets-2026-12-04/microduck_with_shark_shell-shell-only.blend) — 68053023 bytes; `sha256:cb0c6b3d6481991cd26b4dfb8a075bf981918b1d86bcda9c42be4ab06e68e56c`.
- [provenance.json](https://github.com/haolin-ou/duck-shell-fit-study/releases/download/shell-assembly-subsets-2026-12-04/provenance.json) — 1301 bytes; `sha256:c4a7ba83aae3af173b744fc656108b761a8fc3e4ff8ccdb92d4470009050401b`.
- [dependency-audit.json](https://github.com/haolin-ou/duck-shell-fit-study/releases/download/shell-assembly-subsets-2026-12-04/dependency-audit.json) — 760 bytes; `sha256:0e150f218b7869b427fadbfbed68300fd90f687003f34dd3a6f4c9f96f250cf0`.
