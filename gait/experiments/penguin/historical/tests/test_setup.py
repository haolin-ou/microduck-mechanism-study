"""Recovery must repair resources even when their revision marker survives."""
import hashlib
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("duck_setup", ROOT / "scripts/setup.py")
setup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(setup)


class SetupRecovery(unittest.TestCase):
    def exercise_repair(self, corrupted):
        with tempfile.TemporaryDirectory(dir=ROOT / ".cache/tmp") as directory:
            root = Path(directory)
            archive = root / ".cache/microduck_rl-test.zip"
            archive.parent.mkdir(parents=True)
            original = 'import os\nimport termios\nimport tty\nVALUE = 42\n'
            with zipfile.ZipFile(archive, "w") as bundle:
                bundle.writestr("upstream/scripts/infer_policy.py", original)
            vendor = root / "vendor/microduck_rl"
            vendor.mkdir(parents=True)
            (vendor / ".source-revision").write_text("test")
            inference = vendor / "scripts/infer_policy.py"
            if corrupted:
                inference.parent.mkdir(parents=True)
                inference.write_text("damaged content")
            source = {"microduck_rl": {
                "repository": "https://github.com/pollen-robotics/microduck_rl",
                "revision": "test",
                "archive_sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
            }}
            with patch.object(setup, "ROOT", root), patch.object(setup, "SOURCES", source), patch.object(setup, "POLICIES", {}):
                setup.main()
            self.assertTrue(inference.is_file())
            self.assertIn("VALUE = 42", inference.read_text())
            self.assertIn('if os.name != "nt":', inference.read_text())

    def test_repairs_missing_resource_despite_matching_revision(self):
        self.exercise_repair(False)

    def test_repairs_corrupt_resource_despite_matching_revision(self):
        self.exercise_repair(True)


if __name__ == "__main__":
    unittest.main()
