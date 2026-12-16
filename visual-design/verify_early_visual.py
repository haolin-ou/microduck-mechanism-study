"""Validate preserved files without executing Blender or rendering."""
from pathlib import Path
import ast
import hashlib
import json
from PIL import Image

ROOT = Path(__file__).resolve().parent
rows = json.loads((ROOT / 'early-visual-manifest.json').read_text())
scripts = images = 0
for row in rows:
    path = ROOT / row['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == row['published_sha256'], row['path']
    if path.suffix == '.py':
        ast.parse(path.read_text(encoding='utf-8-sig'))
        scripts += 1
    elif path.suffix == '.png':
        with Image.open(path) as picture:
            picture.load()
            assert picture.width > 0 and picture.height > 0
        images += 1
assert (scripts, images) == (6, 8)
print(json.dumps({'files': len(rows), 'source_python_parsed': scripts,
                  'images_decoded': images, 'source_hashes_verified': True,
                  'blender_executed': False, 'physics_or_hardware_verified': False}, indent=2))
