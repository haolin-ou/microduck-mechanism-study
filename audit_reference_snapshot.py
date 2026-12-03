"""Verify recovered reference-robot records without simulation or policy execution."""
from pathlib import Path
import ast, hashlib, json, math
ROOT = Path(__file__).resolve().parent / "reference_robot"
manifest = json.loads((ROOT / "source-manifest.json").read_text())
for row in manifest:
    p = ROOT / row["file"]
    assert hashlib.sha256(p.read_bytes()).hexdigest() == row["published_sha256"], p.name
    if p.suffix == ".py": ast.parse(p.read_text(encoding="utf8"))
    if p.suffix == ".json": json.loads(p.read_text(encoding="utf8"))
result = {"files_verified": len(manifest), "new_dynamics_run": False, "scenarios": {}}
model_hashes = set()
for name in ("fold", "roll"):
    report = json.loads((ROOT / ("FINAL_clearance_" + name + "_705g.json")).read_text())
    model_hashes.add(report["robot_xml_sha256"])
    samples = report["samples"]
    assert len(samples) == 26
    assert report["all_sampled_poses_passed"] == all(s["passed"] for s in samples)
    failures = []
    for sample in samples:
        assert len(sample["qpos"]) == 22 and all(math.isfinite(x) for x in sample["qpos"])
        collisions = [p for p in sample["pairs_with_overlapping_aabb"] if p.get("intersection_mm3", 0) is not None and p.get("intersection_mm3", 0) > sample["tolerance_mm3"]]
        assert sample["intersection_count"] == len(collisions)
        assert sample["unknown_pairs"] == 0
        assert sample["passed"] == (not collisions)
        failures.extend({"time_s": sample["elapsed_motion_s"], "part": p["part"]["mesh_name"], "hardware": p["hardware"]["mesh_name"], "intersection_mm3": p["intersection_mm3"]} for p in collisions)
    result["scenarios"][name] = {"sample_count": len(samples), "historical_all_passed": report["all_sampled_poses_passed"], "failures": failures, "estimated_model_mass_kg": report["model_mass_kg"]}
assert len(model_hashes) == 1
result["historical_model_sha256"] = next(iter(model_hashes))
print(json.dumps(result, indent=2))
