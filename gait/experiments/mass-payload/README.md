# Mass controls and simulated mouth payload

The existing `model_editor` source is preserved as a distinct experiment. Overall size changes geometry, joint locations, mass and inertia; total mass adjustment preserves selected servo masses and redistributes remaining structural mass. Imported geometry uses approximations described in the archived editor README.

The mouth-payload preset uses a **20 g, 18 mm** object, requested walking speed **0.34 m/s**, and head stabilization. Gripping uses a releasable MuJoCo weld, not jaw-contact/friction simulation. The 1–200 g configuration range is an input range, **not a validated payload capacity**.

Historical `evidence/overall-verification.json` records 46 tests, 0 failures, 0 errors. Historical `ui-verification.json` records held/running flags, uprightness 0.9926656 and XY displacement [0.7396810, 0.3713758] m. These reports were not rerun as physics tests here. The summary does not supply a complete trial duration or a controlled payload-vs-baseline sweep; it cannot establish maximum payload, robustness or energy efficiency.

The fresh offline audit exercises the actual `grasp_config.py` validator, including nonfinite values, booleans masquerading as numbers, out-of-range masses and the saved preset. The full editor depends on the missing original runtime/vendor resources and MuJoCo; no robot was connected.

![Historical simulated payload](evidence/holding-scene.png)
