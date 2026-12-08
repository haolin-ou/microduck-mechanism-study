# Microduck Model Editor

[Original Chinese guide](README.md) · [English screenshots](../gallery/english/README.md)

The editor lets you adjust Microduck geometry, mass distribution, servo parameters and payload settings. Its English launcher uses the same archived parameter and simulation code as the Chinese launcher.

## Open the English interface

Use Python 3.11 with Tk installed. From the repository root:

```console
python -m pip install -r editor-ui-requirements.txt
python model_editor/editor_en.py --preview
```

On Windows, `open-editor-en.cmd --preview` opens the same interface. Preview mode lets you edit, validate, open and save JSON presets. It displays a static historical model image and disables live movement, geometry measurement and scene export.

To run the simulation, supply a complete external runtime with a compatible `duck_sim.py` (including the `posture` argument), Microduck MJCF/meshes, pretrained ONNX policy, BAM and policy runtime dependencies:

```console
python model_editor/editor_en.py --project PATH_TO_COMPLETE_MICRODUCK_RUNTIME
python model_editor/editor.py --project PATH_TO_COMPLETE_MICRODUCK_RUNTIME
```

The first command opens English. The second opens Chinese. The required live assets are unavailable in this archive, so the new screenshots and validation cover the parameter interface only.

| Panel | What you can configure |
| --- | --- |
| Overall | Target standing height and total mass. Zero uses automatic values. |
| Structure | Scale legs, torso, head and feet, and adjust hip spacing. |
| Physics | Set torso mass multiplier, fore/aft and vertical torso COM offsets (±50 mm), and sliding friction. |
| Color | Set visible part colors. |
| Assembly | Attach wings, a shell or a binary STL. Set mass, placement, thickness and collision. Disabling collision retains positive mass. |
| Servo | Set mass, torque, speed and gain for each of the 14 joints or use a Feetech preset. Model values are simulation inputs. |
| Grasp | Set a payload's mass and size, head/neck pose and commanded walking speed. The included demonstration preset requests 0.34 m/s with a 20 g cube. |
| Shell | Set display and proportions, and inspect sampled collisions with a compatible live model and Blender. |

In a complete runtime, select **Apply & Reset** before trial walking. Choose **Slow Cadence** or **Original Gait** from the gait menu. The grasp panel's target walking speed is a command to the existing policy. Actual speed and balance depend on the resulting dynamics. The payload uses an ideal releasable fixed constraint, and imported STL collision and inertia use a box approximation.

**Save Preset** writes the current fields in the existing JSON schema. Move a preset with its companion `_assets` folder if it contains imported parts. The simulated robot's upstream controller and policy are reused across both languages.
