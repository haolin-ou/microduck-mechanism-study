import hashlib
import io
from pathlib import Path
import tempfile
import unittest
from assemble_release import assemble


class AssemblyTests(unittest.TestCase):
    def fixture(self):
        data = {'model.blend.part001': b'BLENDER', 'model.blend.part002': b'-fixture'}
        whole = b''.join(data.values())
        model = {'name': 'model.blend', 'size': len(whole), 'sha256': hashlib.sha256(whole).hexdigest(),
                 'parts': [{'name': name, 'size': len(value), 'sha256': hashlib.sha256(value).hexdigest()} for name, value in data.items()]}
        return data, whole, model

    def test_valid_parts_reconstruct_exact_file(self):
        data, whole, model = self.fixture()
        with tempfile.TemporaryDirectory() as folder:
            result = assemble(model, lambda p: io.BytesIO(data[p['name']]), Path(folder))
            self.assertEqual(result.read_bytes(), whole)

    def test_corrupt_part_leaves_no_published_file(self):
        data, _, model = self.fixture()
        data['model.blend.part002'] = b'corrupt!'
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                assemble(model, lambda p: io.BytesIO(data[p['name']]), Path(folder))
            self.assertEqual(list(Path(folder).iterdir()), [])

    def test_existing_file_is_never_overwritten(self):
        data, _, model = self.fixture()
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / model['name']
            target.write_bytes(b'keep existing')
            with self.assertRaises(FileExistsError):
                assemble(model, lambda p: io.BytesIO(data[p['name']]), Path(folder))
            self.assertEqual(target.read_bytes(), b'keep existing')

    def test_path_escape_is_rejected(self):
        data, _, model = self.fixture()
        model['name'] = '../escape.blend'
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                assemble(model, lambda p: io.BytesIO(data[p['name']]), Path(folder))


if __name__ == '__main__':
    unittest.main()
