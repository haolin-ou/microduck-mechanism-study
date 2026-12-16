from pathlib import Path
import hashlib
import json
import math
import struct

ROOT = Path(__file__).resolve().parent
records = ROOT.parents[1] / 'evidence' / 'component-fit-records'
metadata_paths = {Path(item['archive_entry']).name: item['path']
                  for item in json.loads((records / 'manifest.json').read_text())}
rows = json.loads((ROOT / 'manifest.json').read_text())
for row in rows:
    data = (ROOT / row['path']).read_bytes()
    assert hashlib.sha256(data).hexdigest() == row['published_sha256']
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + count * 50 and count == row['triangles']
    candidates = json.loads((records / metadata_paths[row['metadata_source']]).read_text(encoding='utf8'))['meshes']
    def filename(item):
        if 'stl' in item:
            return item['stl'].replace('\\', '/').split('/')[-1]
        prefix = 'head' if row['metadata_source'].startswith('head') else 'torso'
        return prefix + '_' + item['id'] + '_world_mm.stl'
    metadata = next(item for item in candidates if filename(item) == row['path'])
    assert count == metadata.get('triangles_count', metadata.get('output_triangles', metadata.get('triangles')))
    lower, upper = [float('inf')] * 3, [-float('inf')] * 3
    for index in range(count):
        values = struct.unpack_from('<12fH', data, 84 + index * 50)
        assert all(math.isfinite(value) for value in values[:12])
        for vertex in range(3):
            for axis in range(3):
                value = values[3 + vertex * 3 + axis]
                lower[axis], upper[axis] = min(lower[axis], value), max(upper[axis], value)
    bounds = metadata.get('reference_bounds_mm', metadata.get('world_bounds_mm', metadata.get('bounds_mm')))
    assert max(abs(a - b) for a, b in zip(lower + upper, bounds[0] + bounds[1])) < 0.001
print(json.dumps({'verified_meshes': len(rows), 'triangles': sum(row['triangles'] for row in rows),
                  'unit': 'mm', 'geometry_or_hardware_rerun': False}, indent=2))
