"""Verify recovered baseline shell STL files without rendering or robot dependencies."""
import hashlib
import json
import math
import struct
from pathlib import Path

root = Path(__file__).resolve().parent / 'assets/plush-shell-export'
record = json.loads((root / 'integrity.json').read_text())
total = 0
for row in record['files']:
    data = (root / row['file']).read_bytes()
    assert hashlib.sha256(data).hexdigest() == row['sha256']
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + 50 * count and count == row['triangles']
    for triangle in struct.iter_unpack('<12fH', data[84:]):
        assert all(math.isfinite(v) for v in triangle[:12])
    total += count
print(json.dumps({'stl_files_verified': len(record['files']), 'triangles': total,
                  'scope': 'File integrity and finite coordinates only; no printability or fit guarantee'}))
