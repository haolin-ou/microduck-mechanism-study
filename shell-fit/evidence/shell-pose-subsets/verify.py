"""Audit preserved shell subsets without loading a robot or executing simulation."""
from pathlib import Path
import hashlib
import json
import zipfile
import numpy as np

root = Path(__file__).resolve().parent
manifest = json.loads((root / 'manifest.json').read_text())
for row in manifest['array_files']:
    path = root / row['path']
    assert path.stat().st_size == row['bytes']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['sha256']
    with zipfile.ZipFile(path) as archive:
        assert set(archive.namelist()) == {k + '.npy' for k in row['selected_keys']}
        for key, expected in row['npy_sha256'].items():
            assert hashlib.sha256(archive.read(key + '.npy')).hexdigest() == expected
for row in manifest['records']:
    raw = (root / row['metadata_file']).read_bytes()
    assert hashlib.sha256(raw).hexdigest() == row['metadata_sha256']
    meta = json.loads(raw)
    with np.load(root / meta['arrays_file'], allow_pickle=False) as arrays:
        keys = set()
        for pose in meta['poses']:
            for mesh in pose['meshes']:
                assert mesh['kind'] == 'shell'
                keys.update((mesh['vertices'], mesh['faces']))
                v, f = arrays[mesh['vertices']], arrays[mesh['faces']]
                assert v.ndim == 2 and v.shape[1] == 3 and np.isfinite(v).all()
                assert f.ndim == 2 and f.shape[1] == 3 and np.issubdtype(f.dtype, np.integer)
                assert not f.size or (f.min() >= 0 and f.max() < len(v))
        assert keys == set(arrays.files)
print(json.dumps({'source_records': len(manifest['records']),
                  'array_files': len(manifest['array_files']),
                  'largest_file_bytes': max(r['bytes'] for r in manifest['array_files']),
                  'hash_and_numeric_checks_passed': True, 'physics_rerun': False}))
