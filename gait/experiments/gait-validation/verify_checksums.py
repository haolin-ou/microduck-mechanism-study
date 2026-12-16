"""Verify the published experiment inputs and evidence."""
import csv
import hashlib
from pathlib import Path

root = Path(__file__).resolve().parent
with (root / 'SHA256.csv').open(newline='', encoding='utf8') as file:
    rows = list(csv.DictReader(file))
for row in rows:
    path = root / row['path']
    if hashlib.sha256(path.read_bytes()).hexdigest() != row['sha256']:
        raise SystemExit(f"Checksum mismatch: {row['path']}")
print(f"Verified {len(rows)} published files")
