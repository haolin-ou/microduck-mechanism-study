"""Offline evidence audit; never launches a simulator, downloads, or hardware."""
from pathlib import Path
import ast
import hashlib
import importlib.util
import json
import math
import sys

ROOT = Path(__file__).resolve().parents[1]

def main():
    manifest=json.loads((ROOT/'SOURCE_MANIFEST.json').read_text(encoding='utf-8'))
    for item in manifest:
        p=ROOT/item['path']
        if hashlib.sha256(p.read_bytes()).hexdigest()!=item['sha256']:
            raise ValueError('Hash mismatch: '+item['path'])
    syntax=0
    for p in ROOT.rglob('*.py'):
        ast.parse(p.read_text(encoding='utf-8-sig'),filename=str(p.relative_to(ROOT)))
        syntax+=1
    json_count=0
    for p in ROOT.rglob('*.json'):
        json.loads(p.read_text(encoding='utf-8-sig'));json_count+=1
    spec=importlib.util.spec_from_file_location('payload_config',ROOT/'experiments/mass-payload/model_editor/grasp_config.py')
    cfg=importlib.util.module_from_spec(spec);spec.loader.exec_module(cfg)
    preset=json.loads((ROOT/'experiments/mass-payload/model_editor/presets/mouth-grasp-demo.json').read_text())
    assert cfg.validate(preset['grasp'])['mass_g']==20
    for mass in (1,20,200): assert cfg.validate({'mass_g':mass})['mass_g']==mass
    invalid=[{'mass_g':x} for x in (0,201,float('nan'),float('inf'),True)]+[{'enabled':1},{'unknown_parameter':1}]
    for case in invalid:
        try: cfg.validate(case)
        except ValueError: pass
        else: raise AssertionError('Invalid payload configuration accepted')
    motion=json.loads((ROOT/'experiments/costume-visual/evidence/motion.json').read_text())
    states=motion['states']; first=states[0]['position_m']; last=states[-1]['position_m']
    delta=[b-a for a,b in zip(first,last)]
    assert all(math.isclose(a,b,abs_tol=1e-8) for a,b in zip(delta,motion['displacement_m']))
    print(json.dumps({'copied_hashes_verified':len(manifest),'python_syntax_files':syntax,'json_files':json_count,'payload_valid_cases':4,'payload_invalid_cases_rejected':len(invalid),'recorded_displacement_recomputed_m':delta,'physics_rerun':False,'training_run':False},indent=2))

if __name__=='__main__': main()
