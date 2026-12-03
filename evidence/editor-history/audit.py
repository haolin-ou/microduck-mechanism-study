from pathlib import Path
import argparse
import ast
import hashlib
import json

ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--source-root', type=Path, default=ROOT.parents[1] / 'model_editor')
args = parser.parse_args()
rows = json.loads((ROOT / 'manifest.json').read_text())
for row in rows:
    path = ROOT / row['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['published_sha256']
    if path.suffix == '.py':
        ast.parse(path.read_text(encoding='utf8'))
checks = json.loads((ROOT / 'deployment-hash-comparison.json').read_text())
for check in checks:
    record = json.loads((ROOT / check['record']).read_text())
    actual = {'matches_current_source': [], 'different_revision': [], 'not_in_current_release': []}
    for name, digest in record['files'].items():
        path = args.source_root / name
        key = ('not_in_current_release' if not path.is_file() else
               'matches_current_source' if hashlib.sha256(path.read_bytes()).hexdigest() == digest else 'different_revision')
        actual[key].append(name)
    assert all(actual[key] == check[key] for key in actual), check['record']
print(json.dumps({'source_records_verified': len(rows), 'deployment_maps_compared': len(checks),
                  'historical_test_summaries_rerun': False}, indent=2))
