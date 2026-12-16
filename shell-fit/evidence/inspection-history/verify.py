"""Verify retained inspection records without running the original helpers."""
from pathlib import Path
from collections import Counter
import ast
import hashlib
import json

ROOT = Path(__file__).resolve().parent
rows = json.loads((ROOT / 'manifest.json').read_text())
scripts = 0
for row in rows:
    path = ROOT / row['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['published_sha256'], row['path']
    if path.suffix == '.py':
        ast.parse(path.read_text(encoding='utf8'))
        scripts += 1
checks = json.loads((ROOT / 'summary-audit.json').read_text())
for check in checks:
    row = next(row for row in rows if row['archive_entry'] == check['archive_entry'])
    report = json.loads((ROOT / row['path']).read_text(encoding='utf8'))
    counts = Counter(pair['status'] for pose in report['poses'] for pair in pose.get('pairs', []))
    assert counts['crossing'] == report['summary']['crossing_pairs']
    assert dict(counts) == check['recounted_pair_statuses']
print(json.dumps({'files_verified': len(rows), 'python_sources_parsed': scripts,
                  'stored_report_recounts': len(checks), 'new_geometry_run': False}, indent=2))
