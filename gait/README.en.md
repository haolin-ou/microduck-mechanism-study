# Microduck Gait Lab

[English](README.en.md) | [Project README](README.md)

Evidence-led exploration of Microduck policy deployment, gait parameters and simulated payloads.

**Status: evidence archive with a runnable offline audit; the full robot runtime is incomplete.** The reproducible milestone is a source/configuration/evidence audit. Historical physics experiments are presented separately from checks rerun during packaging. No policy was trained for this release.

## Three separate experiments

| Experiment | Contribution visible in local source | Evidence and boundary |
|---|---|---|
| [Penguin gait](experiments/penguin/README.md) | Low-pose joint servos, foot trajectories, inverse kinematics, start/stop ramp, measurements | Recovered snapshots from different dates; original runtime and verification JSON missing |
| [Mass and payload](experiments/mass-payload/README.md) | Overall mass/size controls, per-servo settings, weighted mouth object and releasable weld | Existing code, presets, screenshots and historical reports; ideal grip, not measured hardware load capacity |
| [Visual costume](experiments/costume-visual/README.md) | Visual shell integration and recorded original-policy simulation | Actual recorded simulation GIF; visual shell adds no mass/contact; stored regressions failed |

## Visual tour of the changes

### Penguin-inspired controller

![Recovered penguin controller commands, not a physics result](experiments/penguin/media/controller-parameters.png)

The recovered controller implements a low foot path, alternating legs, hip sway and gradual starts/stops. This new plot explains the actual saved equations and parameters; **it is not a simulation screenshot or a measured trajectory**. The penguin-specific recording and final runtime remain missing. [Source and reproduction details](experiments/penguin/README.md#controller-parameter-illustration).

### Visual shell integration: costume and original robot

![Historical comparison of costume and original Microduck](experiments/costume-visual/gallery/costume-and-original.png)

An original project render comparing the visual shell with the underlying Pollen Robotics Microduck. This appearance experiment is separate from the penguin controller: its costume adds no mass or contact geometry. [All seven original screenshots and their provenance](experiments/costume-visual/gallery/README.md).

### Mass controls and simulated payload

![Mass and geometry controls](experiments/mass-payload/evidence/overall-overall.png)

![Simulated mouth payload](experiments/mass-payload/evidence/holding-scene.png)

These historical interface images show mass/geometry controls and the simulated mouth-object experiment. The saved payload preset is **20 g / 18 mm**, held with an ideal releasable weld. They do not establish a physical robot's carrying capacity or a controlled before/after weight comparison. [Settings, recorded checks and limitations](experiments/mass-payload/README.md).

### Recorded simulation motion

![Historical costume simulation preview](media/costume-preview.gif)

The GIF is a 4-second, 360-pixel, 8 fps excerpt of the existing simulation recording, not a new simulation and not real hardware. It is **not** the missing penguin-specific recording. The complete original 8-second GIF remains in the costume evidence folder.

## What can be reproduced now

Use Python 3.11+ from this directory; the audit needs only the standard library, no network, simulator, GPU, hardware or paid service:

```sh
python -B tools/audit.py
```

The audit verifies copied file hashes, parses Python/JSON, exercises the existing payload configuration validator with boundary and invalid inputs, and recomputes displacement from recorded states. See [validation results](docs/VALIDATION.md). A passing audit is not a successful physics regression or proof of hardware performance.

## Policy deployment and hardware video

The user identifies the duck hardware video as **testing/tuning an existing policy on a real robot** and confirms that the original is stored on another computer. That classification is retained. The actual hardware video, matching deployment logs, hardware configuration and trial identifiers were not present in the selected local files, so no hardware clip or numerical hardware result is included here. The simulation GIF above must not substitute for that evidence. Hardware footage can be added in a later evidence-backed update.

The historical setup pins Microduck RL, BAM and an upstream ONNX policy and verifies downloaded hashes. Its Windows patch guards Unix-only `termios`/`tty` imports. **Do not run the archived setup as a supported installer:** its two resource-recovery tests currently produce one failure and one error. Missing runtime modules and assets also prevent the archived README's launch commands from being reproduced as a complete installation.

## Sources, attribution and contribution limits

See [provenance](docs/PROVENANCE.md) and [third-party notice](third_party/NOTICE.md). Source shows local integration and simulation changes; it does not establish sole authorship. These experiments were developed with AI assistance. The original local Git branch has no commits, so no historical Git authorship or chronology is fabricated.

No upstream trained policy, vendor mesh, CAD archive, private coursework, eye-controller project, unrelated walking-robot redesign, credentials, caches or virtual environments are packaged. Upstream policy training must not be listed as a personal contribution. No independent training logs/checkpoints were identified in this selected evidence.

## Reproduction scope

The supported entry point is the offline audit above. Historical launch scripts are retained as evidence and must not be interpreted as a supported installation procedure. Missing runtime components, failed recovery tests and missing hardware footage are tracked explicitly in the experiment READMEs and validation report.

## Recovered costume assets and frames

These recovered files extend the historical evidence archive. Their checks verify preserved artifacts; they do not establish new hardware, training or full-scene simulation results. Existing failures and reproduction limits remain applicable.

- [66 original costume meshes](experiments/costume-visual/assets/README.md)
- [Seven historical simulation screenshots](experiments/costume-visual/gallery/README.md)

[Recovered historical notes and logs](evidence/recovered-notes/README.md) distinguishes original recorded claims from current validation.

## Gait validation

[Gait validation through stage 3](experiments/gait-validation/README.en.md)
