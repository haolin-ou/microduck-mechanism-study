"""Verify recovered shell files and preset bounds, not collision or printability."""
from pathlib import Path
import hashlib, json, math, struct
ROOT = Path(__file__).resolve().parent
for row in json.loads((ROOT / "provenance.json").read_text()):
    assert hashlib.sha256((ROOT / row["file"]).read_bytes()).hexdigest() == row["sha256"], row["file"]
preset = json.loads((ROOT / "preset.json").read_text(encoding="utf8"))
assert len(preset["parts"]) == 27
count = 0
for part in preset["parts"]:
    path = (ROOT / part["mesh_file"]).resolve()
    assert path.is_relative_to(ROOT.resolve())
    data = path.read_bytes()
    triangles = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * triangles
    lo = [math.inf] * 3
    hi = [-math.inf] * 3
    for face in struct.iter_unpack("<12fH", data[84:]):
        assert all(math.isfinite(v) for v in face[:12])
        for start in (3, 6, 9):
            for axis in range(3):
                lo[axis] = min(lo[axis], face[start + axis])
                hi[axis] = max(hi[axis], face[start + axis])
    for axis in range(3):
        assert abs((hi[axis] - lo[axis]) * 1000 - part["size_mm"][axis]) < 0.001, (part["id"], "size", axis)
        assert abs((hi[axis] + lo[axis]) * 500 - part["pos_mm"][axis]) < 0.001, (part["id"], "center", axis)
    assert part["mass_g"] == 0 and part["collision"] is False
    count += triangles
print(json.dumps({"mesh_files": 27, "triangles": count, "hashes_verified": True, "finite_coordinates": True, "preset_bounds_match_within_mm": 0.001, "shell_mass_assigned_g": 0, "collision_enabled": False, "new_geometry_or_physics_run": False}, indent=2))
