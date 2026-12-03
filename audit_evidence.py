"""Reproduce a bounded evidence audit; no MuJoCo, model downloads or training."""
import ast
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    manifest = json.loads((ROOT / 'source-manifest.json').read_text())
    parsed = 0
    for row in manifest:
        p = ROOT / row['path']
        assert hashlib.sha256(p.read_bytes()).hexdigest() == row['sha256']
        if p.suffix == '.py':
            ast.parse(p.read_text(encoding='utf-8-sig'), filename=p.name)
            parsed += 1
    source = ROOT / 'mechanical_robot'
    cfg = json.loads((source / 'config.json').read_text())
    motion = json.loads((source / 'motion_config.json').read_text())
    static = json.loads((source / 'review_static.json').read_text())
    assert math.isclose(static['mass_kg'], static['component_mass_kg'], abs_tol=1e-12)
    assert static['minimum_inertia_eigenvalue'] > 0
    assert len(motion['fold_targets_by_name']) == 14
    assert all(math.isfinite(x) for x in motion['fold_targets_by_name'].values())
    for sample in cfg['swept_regression_samples']:
        assert len(sample['qpos']) == 21
        assert all(math.isfinite(x) for x in sample['qpos'])
    relevant = [x for x in static['cad_overlaps']
                if (x['hardware_pair'] or not x['same_body']) and x['volume_mm3'] > 10]
    report = {
        'source_hashes_passed': len(manifest), 'python_ast_passed': parsed,
        'stored_mass_accounting_matches': True,
        'stored_mass_kg': static['mass_kg'], 'finite_joint_targets': 14,
        'finite_21_coordinate_regression_samples': len(cfg['swept_regression_samples']),
        'historical_cad_overlap_records': len(static['cad_overlaps']),
        'historical_hardware_or_moving_overlap_records_above_10_mm3': len(relevant),
        'static_model_sha256': static['model_sha256'],
        'regression_source_sha256': cfg['swept_regression_source_sha256'],
        'hashes_identical': static['model_sha256'] == cfg['swept_regression_source_sha256'],
        'scope': 'Stored evidence consistency only; no new geometry, physics or hardware validation',
        'unresolved': ['Different static and regression source hashes: do not combine them as one verified model version.',
                       'Referenced generated scene and final motion/trajectory reports are missing.',
                       'Target limit compliance requires the missing model; finite numbers alone do not establish it.'],
    }
    (ROOT / 'audit-result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
