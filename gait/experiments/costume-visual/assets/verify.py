"""Check recovered costume assets without loading a policy or robot runtime."""
from pathlib import Path
import hashlib
import json
import math

ROOT = Path(__file__).resolve().parent
rows = json.loads((ROOT / 'provenance.json').read_text())
for row in rows:
    assert hashlib.sha256((ROOT / row['path']).read_bytes()).hexdigest() == row['published_sha256'], row['path']
manifest = json.loads((ROOT / 'manifest.json').read_text())
vertices_total = triangles_total = 0
for part in manifest['parts']:
    name = part['name'] + '.obj'
    assert Path(name).name == name
    vertices, faces = [], []
    for line in (ROOT / 'meshes' / name).read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        assert fields[0] not in ('mtllib', 'usemtl')
        if fields[0] == 'v':
            vertex = tuple(float(value) for value in fields[1:4])
            assert len(vertex) == 3 and all(math.isfinite(value) for value in vertex)
            vertices.append(vertex)
        elif fields[0] == 'f':
            faces.append([int(value.split('/')[0]) for value in fields[1:]])
    assert len(vertices) == part['vertices'] and len(faces) == part['faces'], name
    assert all(len(face) == 3 and all(1 <= index <= len(vertices) for index in face) for face in faces), name
    vertices_total += len(vertices)
    triangles_total += len(faces)
print(json.dumps({'mesh_files': len(manifest['parts']), 'vertices': vertices_total,
                  'triangles': triangles_total, 'asset_checks_passed': True,
                  'physics_rerun': False}, indent=2))
