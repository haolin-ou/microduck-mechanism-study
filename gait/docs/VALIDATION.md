# Verification performed for this review copy

Run date: 2026-11-26. Python: 3.11.15. No training, physics rerun, hardware connection or paid service was used.

## Supported offline milestone — PASS

Command: `python -B tools/audit.py` from the repository root.

- 88 copied source/evidence hashes verified against the public manifest.
- 62 Python files parsed successfully (syntax only; missing imports are not certified).
- 15 JSON files parsed successfully.
- Existing `grasp_config.py`: 4 valid cases accepted (saved preset and mass boundaries); 7 invalid cases rejected, including NaN, infinity and boolean numeric inputs.
- Recorded costume displacement independently recomputed from first/last stored positions: `[0.5764220427285359, 0.12813970267893382, 0.0005119100883328176]` m, matching the recorded summary. This checks internal record consistency, not simulator correctness.

## Archived setup recovery tests — FAIL

Prerequisite: create `experiments/penguin/historical/.cache/tmp`.

```sh
python -B -m unittest discover -s experiments/penguin/historical/tests -p test_setup.py -v
```

Observed: **2 tests, 1 failure, 1 error**. With a surviving revision marker, missing `scripts/infer_policy.py` causes FileNotFoundError, while a corrupted file is not repaired. The fixture mocks upstream sources and policies; no network download or training was executed. These mismatched recovered versions have not been silently modified to manufacture a passing historical record.

## Historical results, not rerun

- Mass editor report: 46 tests, 0 failures, 0 errors.
- Payload UI report: held/running flags and movement observation; not a controlled mass sweep.
- Costume regression-red: 5 failures. Costume regression: 5 errors. Both retained.
- Penguin distance/height/stop numbers survive only in the historical README; corresponding measurement artifact is missing.

## Exclusions and review

Source selection excluded caches, virtual environments, trained model files, vendor geometry, unrelated robot projects and coursework. A text scan found no private-key headers, common GitHub/AWS key patterns, credential assignments or the local username in this copy. This is a bounded scan, not a guarantee against all secrets. Selected screenshots were visually inspected; the compact GIF preserves existing recorded frames.

Full MuJoCo dynamics, hardware performance, the user-mentioned real-robot video, exact final runtime versions and complete model/media rights clearance remain unverified. The repository must not be described as a working end-to-end simulator release.
