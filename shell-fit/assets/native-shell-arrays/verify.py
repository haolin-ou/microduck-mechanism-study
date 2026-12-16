from pathlib import Path
import hashlib,json
import numpy as np
root=Path(__file__).resolve().parent
rows=json.loads((root/'manifest.json').read_text())
for row in rows:
 p=root/row['path']
 assert hashlib.sha256(p.read_bytes()).hexdigest()==row['published_sha256']
 with np.load(p,allow_pickle=False) as arrays:
  assert len(arrays.files)==row['mesh_count']*2
  for key in arrays.files:
   a=arrays[key]
   assert a.ndim==2 and a.shape[1]==3 and np.isfinite(a).all()
   if key.endswith('_f'):
    assert np.issubdtype(a.dtype,np.integer)
    v=arrays[key[:-2]+'_v']
    assert not a.size or (a.min()>=0 and a.max()<len(v))
print(json.dumps(dict(source_records=len(rows),distinct_files=len(set(r['path'] for r in rows)),hashes_and_numeric_arrays_passed=True,physics_rerun=False)))
