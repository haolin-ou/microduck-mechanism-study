from pathlib import Path
import argparse
import hashlib
import json

ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--mesh-root', type=Path, default=ROOT.parent / 'plush-shell-export' / 'meshes')
args = parser.parse_args()
rows = json.loads((ROOT / 'provenance.json').read_text())
checked = 0
for row in rows:
    path = ROOT / row['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['published_sha256']
    data = json.loads(path.read_text(encoding='utf8'))
    parts = data['parts'] if isinstance(data, dict) else data
    assert len(parts) == 24 and len({part['id'] for part in parts}) == 24
    mappings = {entry['part_id']: entry for entry in row['mesh_mappings']}
    for part in parts:
        mapping = mappings[part['id']]
        assert part['mesh_file'] == '../plush-shell-export/meshes/' + mapping['mesh']
        assert Path(mapping['mesh']).name == mapping['mesh']
        assert hashlib.sha256((args.mesh_root / mapping['mesh']).read_bytes()).hexdigest() == mapping['verified_mesh_sha256']
        assert part['mass_g'] == 0 and part['collision'] is False
        checked += 1
print(json.dumps({'configs': len(rows), 'mesh_mappings_verified': checked,
                  'new_meshes_added': 0, 'physics_or_hardware_verified': False}, indent=2))
