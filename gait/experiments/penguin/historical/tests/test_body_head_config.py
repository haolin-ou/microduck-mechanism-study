"""Configuration guardrails for optional physical pose coordination."""
import json
from pathlib import Path
import tempfile
import unittest
from duck_tempo import WalkingTempo

ROOT = Path(__file__).resolve().parents[1]

class BodyHeadConfigTests(unittest.TestCase):
    def test_rejects_nonfinite_or_excessive_pose_parameters(self):
        base = json.loads((ROOT / "poses/tempo-before-body-head.json").read_text())
        invalid = {
            "body_hip_pitch_bias_rad": (-.01, .201, float("nan"), float("inf")),
            "body_blend_s": (0, .09, 2.01, float("nan")),
            "head_roll_gain": (-.01, 3.01, float("nan"), float("inf")),
            "head_roll_filter_s": (0, .019, .501, float("nan")),
            "head_blend_in_s": (0, .09, 2.01, float("nan")),
            "head_blend_out_s": (0, .09, 2.01, float("nan")),
        }
        with tempfile.TemporaryDirectory(dir=ROOT / ".cache") as directory:
            path = Path(directory) / "pose.json"
            for field, values in invalid.items():
                for value in values:
                    with self.subTest(field=field, value=value):
                        path.write_text(json.dumps(dict(base, **{field: value})))
                        with self.assertRaisesRegex(ValueError, field):
                            WalkingTempo(path)

if __name__ == "__main__":
    unittest.main()
