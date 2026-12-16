"""Integrity checks only; no scene execution, physics or rendering."""
import ast
import hashlib
import json
from pathlib import Path
from PIL import Image

root = Path(__file__).resolve().parent
manifest = json.loads((root / 'source-manifest.json').read_text())
images = scripts = 0
for record in manifest:
    path = root / record['path']
    assert hashlib.sha256(path.read_bytes()).hexdigest() == record['published_sha256']
    if path.suffix == '.png':
        with Image.open(path) as picture:
            picture.verify()
        images += 1
    elif path.suffix == '.py':
        ast.parse(path.read_text(encoding='utf8'), filename=record['path'])
        scripts += 1
print(json.dumps({'hashes_verified': len(manifest), 'png_decoded': images,
                  'python_parsed': scripts, 'rendering_rerun': False}, indent=2))
