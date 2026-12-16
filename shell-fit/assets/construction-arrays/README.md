# Historical construction and clearance arrays

Eight original NPZ files preserve intermediate numeric geometry used by the retained local shell-fitting scripts. They contain support-plane/convex envelopes, opening cutters, shoe patches, coverage-proof surfaces and side-separation volumes. These are algorithm-generated construction shapes derived from the Microduck robot or local shell envelopes, not new robot designs or evidence of successful physical fit. Pollen Robotics Microduck attribution and the repository's upstream model rights limitations apply; no unrestricted commercial rights are granted.

**Units differ:** feet and leg-sleeve construction arrays use millimetres; head and torso cutters use metres. See the per-file manifest and original generator. All coordinates retain their original historical reference-frame meaning. Do not combine the arrays without the matching transformations and scale conversion.

Hashes, numeric loading without pickle, finite 3D vertices, triangular integer indices and index bounds were verified. Recorded bounds in this manifest were recomputed from the stored arrays. The original Boolean operations, swept-clearance guarantees and coverage results were not rerun. A file called safe_volume or proof_meshes is a construction artifact, not a successful validation verdict. Existing interference and regression failures remain unresolved.

These inputs do not restore the entire original runtime: scripts still reference missing upstream robot snapshots and configuration. No training, rendering or hardware experiment was run during recovery. Existing original metadata and failures are preserved in evidence/component-fit-records and evidence/inspection-history. Original file bytes and source paths are recorded in manifest.json.
