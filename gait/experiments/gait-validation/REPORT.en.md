# MicroDuck stock policy and shell validation

We ran the stock XL330 baseline first, then added a 20 g test shell. Both configurations used the same policy, floor, controller settings, and three paired initial angular velocities. Each trial ran for 24 seconds with 2 seconds to settle, 20 seconds with a forward command, and 2 seconds with a stop command. The trunk had a free root joint, with no external supports or imposed poses. The shell was an 88 × 88 × 66 mm five-sided open-bottom box with 2 mm walls and a center at (−6, 0, 14) mm in trunk coordinates. Its five panels participated in collision detection and contributed mass and inertia. Total mass increased from 737.24 g to 757.24 g.

| Configuration | Passed | Forward speed (m/s) | Forward distance (m) | Absolute lateral drift (m) | RMS tilt | Maximum stance slip path (mm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Stock baseline | 3/3 | 0.0604–0.0661 | 1.21–1.32 | 0.77–0.89 | 2.29–2.31° | 3.67–4.68 |
| 20 g shell | 3/3 | 0.0578–0.0586 | 1.15–1.17 | 0.52–0.73 | 2.24–2.28° | 5.24–6.41 |

There were no falls across the six trials. Baseline trials had 88–92 support alternations, and shell trials had 72–78. The shell recorded no penetration above 0.5 mm. The shell trials were slightly slower and had more slip, but met the acceptance criteria, with the same policy weights and shell design retained for the correction runs. Tracking of the 0.30 m/s command and straight-line travel were both limited. These results apply only to the tested shell and flat-floor simulation conditions. A production shell and physical robot remain unvalidated.

## Heading correction

With a zero yaw-rate command, mean lateral velocity in body coordinates was only 0.0016–0.0036 m/s. The robot's rightward yaw accounted for most of the lateral drift in world coordinates. Both configurations used the same bounded feedback. During the walking phase, the controller multiplied the shortest angular error from the initial heading by 2 s⁻¹, clipped it to ±0.60 rad/s, and sent it through the policy's existing yaw-rate input. The yaw-rate command was zero during settling and stopping. The model, BAM, ONNX weights, and other command components stayed the same. We chose the parameters with initial condition 0 and held them fixed for the other two paired initial conditions.

| Configuration | Passed | Peak absolute yaw over 24 s | Absolute lateral drift at 24 s (m) | Forward speed (m/s) | Support alternations | Maximum stance slip path (mm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Baseline, zero yaw rate | 3/3 | 70.14–94.23° | 0.771–0.891 | 0.0604–0.0661 | 88–92 | 3.67–4.68 |
| Shell, zero yaw rate | 3/3 | 59.60–73.29° | 0.514–0.731 | 0.0578–0.0586 | 72–78 | 5.24–6.41 |
| Baseline, heading feedback | 3/3 | 6.49–9.47° | 0.006–0.025 | 0.0139–0.0336 | 14–36 | 5.20–7.90 |
| Shell, heading feedback | 3/3 | 7.88–9.35° | 0.018–0.071 | 0.0285–0.0731 | 31–80 | 5.28–6.60 |

With feedback, all six trials finished the forward phase within 10° of the initial heading and passed the original walking, fall, slip, and interference criteria. The improvement came with a cost. All three corrected baseline trials moved more slowly. Corrected shell speed and support alternations varied substantially across initial conditions, and all speeds remained well below the 0.30 m/s command. The corrected runs are in [baseline_heading_20s](results/baseline_heading_20s/summary.json) and [shell_heading_20s](results/shell_heading_20s/summary.json). Independent checks recalculated metrics from all 12 NPZ traces and verified that the feedback reached the policy's yaw-rate input.

## Acceptance and verification


- Forward displacement had to exceed 0.10 m. A single-support event required one foot >3 mm clear and the other <1 mm from the floor for at least 40 ms. Each leg needed at least three events, with at least five support alternations.
- A tilt >60° or trunk height <55 mm persisting at least 0.20 seconds counted as a fall anywhere in the trial. The forward-phase slip path during any continuous stance had to be ≤15 mm, and shell penetration had to be ≤0.5 mm.
- BAM XL330 M6 ran at 7.4 V, proportional gain 200, voltage-drop gain 0.1, and a 6 V minimum. MuJoCo ran at 200 Hz and the policy at 50 Hz. The CPU simulation used the stiff joint friction constraint settings from the training reference. The formal zero-yaw-rate results are in `baseline_20s` and `shell_initial_20s`.
- All seven unit tests passed. Independent reruns of trial 0 for both configurations reproduced every saved pose, observation, and action exactly. Each formal run includes JSON and NPZ files.

Replay and `results/heading_audit.json` show a second tradeoff: from the start of the forward command to the first confirmed single-support frame, the original robot took 2.34–3.18 seconds without feedback and 12.92–17.20 seconds with it. The shelled robot took 4.98–6.14 seconds without feedback and 4.70–14.06 seconds with it. This event requires actual ground contact opposite a foot lifted more than 3 mm. Heading hold meets this simulation's acceptance checks, but slow and variable starts limit the practical result.

## Startup command optimization

With the 0.30 m/s command and heading feedback, a small rightward yaw before the first step produces a yaw-rate command of about +0.02 to +0.056 rad/s. In several initial conditions, forward speed stayed near zero for a long period after slight initial motion. Once walking began, most two-second forward speeds were 0.091–0.098 m/s. With initial condition 0, delaying heading feedback for four seconds and restoring it linearly over one second moved the first qualifying lift from 12.94 to 3.20 s on the stock robot and from 13.84 to 5.54 s with the shell. Those times are close to the corresponding zero-yaw-command runs. This supports an effect of early feedback on startup in the two conditions tested.

Using initial condition 0, we compared four- and six-second feedback delays and three short forward-speed commands. The selected profile sends 0.40 m/s for one second, then 0.30 m/s, with heading feedback enabled from the first control tick. The 0.35 m/s × 2 s profile produced lower binned speed variability and more lateral drift on the stock robot. The 0.50 m/s × 1 s profile started sooner and produced greater binned speed variability and drift. All exploratory runs are preserved under `results/startup_probe_*`.

With the profile fixed, the stock and shell cases were paired against their constant-0.30 m/s heading-feedback controls. The runs reused the three original angular-velocity conditions and added four predetermined conditions withheld from profile selection. The new initial angular velocities were (0.025, 0.025, 0.015), (−0.025, −0.025, −0.015), (0.015, −0.035, −0.025), and (−0.015, 0.035, 0.025) rad/s. All 28 runs used the same flat floor, model for each configuration, BAM dynamics, ONNX weights, and acceptance criteria.

| Configuration | Accepted | First qualifying lift (s) | Sustained 5 cm advance (s) | Mean forward speed (m/s) | 0–20 s binned speed SD (m/s) | 8–20 s binned speed SD (m/s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Stock control | 6/7 | 5.36–17.86 | 5.72–18.22 | 0.0006–0.0696 | 0.0017–0.0414 | 0.00013–0.04309 |
| Shell control | 7/7 | 4.72–16.54 | 5.06–16.86 | 0.0177–0.0731 | 0.0345–0.0466 | 0.00113–0.04646 |
| Stock optimized startup | 7/7 | 0.40 | 0.58–0.60 | 0.0938–0.0950 | 0.0041–0.0050 | 0.00069–0.00171 |
| Shell optimized startup | 7/7 | 0.40 | 0.58 | 0.0953–0.0962 | 0.0034–0.0050 | 0.00074–0.00123 |

A qualifying lift requires more than 3 mm of clearance and contact on the other foot for at least two consecutive 50 Hz samples. Time starts at the recorded state immediately before the first walking command, one sample earlier than the preceding replay audit uses. Sustained advance is 5 cm of world-x trunk displacement from that state held for 25 consecutive 50 Hz samples, a 0.5 s sampling window. Stock control trial 3 reached neither startup event. Its near-zero speed accounts for the low end of the stock-control speed SD range. After the first qualifying lift in each optimized run, the same foot next touched down 50–57 mm forward of its pre-lift position along world x. The run-wise medians across corresponding touchdowns were 34–35 mm.

Binned speed is world-x displacement divided by each consecutive two-second interval. Optimized first-bin speeds were 0.105–0.110 m/s, with run means of 0.0920–0.0949 m/s over seconds 8–20. Later variability was comparable to intervals where the controls had already entered a gait. The main improvement was removing the long stationary startup. Two-second bins smooth within-step speed variation, and steady forward speed remains below the 0.30 m/s command.

| Configuration | Peak absolute yaw, full run | Final walking heading error, absolute | 24 s lateral displacement, absolute (m) | Maximum stance slip path (mm) |
| --- | ---: | ---: | ---: | ---: |
| Stock control | 1.92–11.00° | 0.04–8.60° | 0.002–0.060 | 5.05–7.91 |
| Shell control | 6.38–10.27° | 0.60–7.89° | 0.003–0.073 | 5.28–7.64 |
| Stock optimized startup | 9.10–11.03° | 4.26–8.60° | 0.054–0.157 | 2.79–3.79 |
| Shell optimized startup | 9.13–10.94° | 0.28–4.45° | 0.044–0.106 | 2.55–3.77 |

All runs finished without a fall or MuJoCo warning, and every shell run recorded zero penetration. Optimized runs met the original 10° limit at the end of walking. Some exceeded 10° during the run, and accumulated lateral drift was generally larger than in the slow-start controls. Per meter of forward walking displacement, the final lateral drift was 2.0–5.9 cm in successful stock controls and 2.9–8.3 cm in optimized stock runs. The corresponding shell ranges were 0.9–7.1 cm and 2.3–5.6 cm. These results cover the simulated flat floor and the stated initial conditions. The profile has yet to be validated on hardware.

All saved arrays in the six original control trajectories were reproduced sample for sample. All 28 new command traces matched the ONNX observation slots at every sample. Each of the 14 optimized trials had exactly 50 samples at 0.40 m/s, covering one second. [Stock control](results/startup_validation_control_baseline/summary.json) · [Shell control](results/startup_validation_control_shell/summary.json) · [Stock optimization](results/startup_validation_pulse40_baseline/summary.json) · [Shell optimization](results/startup_validation_pulse40_shell/summary.json)

## Sources

The bundled model is from the training snapshot imported from `fanhao375/microduck_rl@d9e1926`, with Pollen Robotics upstream base `d424a0c`. The ONNX file is Pollen Robotics' published v5 `velstand.onnx`, with 61 inputs and 14 outputs. BAM is pinned to `62bd8ce12154340be97e06f7f41a0ca8f116d967`. See the bundled model and policy directories for licensing and source records.

| File | SHA-256 |
| --- | --- |
| Model MJCF | `4773ede589412f60b331abbacd38f53e8936c50a384a136c21c9de84f9dd45d6` |
| Policy ONNX | `1c659be55da94bc5753b707de5c6a3e7c49931e05ca3b6991615cef1a8ba9a45` |

Published baseline and heading summary copies normalize source and policy paths and the launcher. Each carries the SHA-256 of its original summary. Trial JSON and NPZ files retain their original bytes.

[Third-party sources and licenses](THIRD_PARTY.md)
