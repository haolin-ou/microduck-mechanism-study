# Provenance and contribution audit

Sources read without modifying the originals:

- Existing local duck project: model editor, costume recorder, presets and saved experiment reports.
- Earlier recovery of the missing `D:/Microduck` directory: independent full-file snapshots from different timestamps. A successful file-write command is not a successful experiment.
- Original local branch `codex/microduck-sim` has no commits; historical Git diffs against upstream are therefore unavailable.

Pinned upstream references are taken from recovered `scripts/setup.py`:

| Component | Source | Revision |
|---|---|---|
| Simulator/model integration | https://github.com/pollen-robotics/microduck_rl | `cb70b792312d559a4da09064d92009079671815f` |
| Actuator model | https://github.com/Rhoban/bam | `62bd8ce12154340be97e06f7f41a0ca8f116d967` |
| Existing trained policy | https://huggingface.co/pollen-robotics/microduck-policies | `1b56c39` (historically recorded short revision) |

Recorded `velstand.onnx` SHA-256: `1c659be55da94bc5753b707de5c6a3e7c49931e05ca3b6991615cef1a8ba9a45`. The binary itself is missing, so its identity was not reverified. These pins describe the recovered September setup; they do not establish that later October experiments used an identical final runtime.

Local additions evidenced by source include Windows input compatibility, low-pose servos, penguin trajectory generation and measurement scripts, editable mass/geometry/servo settings, saved presets, and the ideal-weld payload experiment. These are integration/controller/tooling contributions, not ownership of upstream robot geometry, BAM or pretrained policies. Exact line-level upstream diffs and sole human authorship are not established.

`SOURCE_MANIFEST.json` records original source-relative paths, hashes and copied-file hashes. Public recovery metadata omits local usernames and chat/session identifiers, retaining experiment-related timestamps, file paths and command exit status. Reports containing the local user's home path have that path replaced with `<LOCAL_USER>`. Original files remain untouched on the source computer.

Media: screenshots and GIFs are existing simulation outputs depicting the upstream robot and local visual changes. Derived preview: FFmpeg, first 4 s, 8 fps, width 360, palette generation/use; no generated or synthesized experiment frames.

Training evidence: none found in the selected project/recovery files. No reward curve, training checkpoint, trainer invocation log, seed record or independently trained policy is provided. The user-classified real-robot video is pretrained-policy deployment/tuning, but the matching file and hardware logs still need to be supplied by the coordinating computer.
