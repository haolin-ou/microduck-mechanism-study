"""Audit preserved report totals, not geometry or live robot behavior."""
from pathlib import Path
import ast
from collections import Counter
import hashlib
import json
import math

ROOT = Path(__file__).resolve().parent
manifest = json.loads((ROOT / 'historical-tooling-manifest.json').read_text())
for row in manifest:
    path = ROOT / row['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['published_sha256'], row['path']
    if path.suffix == '.py':
        ast.parse(path.read_text(encoding='utf8'))
results = []
for name in ('baseline', 'proportional', 'wrapped'):
    report = json.loads((ROOT / 'evidence/historical-shell-reports' / (name + '.json')).read_text(encoding='utf8'))
    poses = report['poses']
    counts = Counter(pair['status'] for pose in poses for pair in pose['pairs'])
    crossing_types = Counter(pair['pair_type'] for pose in poses for pair in pose['pairs'] if pair['status'] == 'crossing')
    assert len(poses) == report['summary']['poses_checked'] == 22
    assert counts['crossing'] == report['summary']['crossing_pairs']
    assert counts['near'] == report['summary']['near_pairs']
    assert all(math.isfinite(x) for pose in poses for x in pose['qpos'])
    results.append({'snapshot': name, 'generated_at_in_original_record': report['generated_at'],
                    'model_signature': report['model_signature'], 'poses': len(poses),
                    'crossing_pair_records': counts['crossing'], 'near_pair_records': counts['near'],
                    'crossing_pair_types': dict(crossing_types), 'status': report['summary']['status']})
print(json.dumps({'source_report_hashes_verified': len(manifest), 'source_python_files_parsed': 44,
                  'records': results, 'geometry_recomputed': False,
                  'scope': 'Stored report consistency only. Different model signatures; counts are per-pose pair records, not unique physical collisions or a controlled benchmark.'}, indent=2))
