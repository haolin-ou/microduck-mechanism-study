"""Load English text without modifying the archived Chinese editor sources.

Only exact catalogued string constants are replaced in memory. Numeric values,
configuration keys, simulation expressions and third-party modules are untouched.
The finder is limited to the editor's own named modules and never writes pyc files.
"""
from __future__ import annotations

import ast
from functools import lru_cache
import importlib.abc
import importlib.util
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
MODULES = frozenset(('appearance', 'appearance_panel', 'editor', 'grasp',
    'grasp_config', 'grasp_panel', 'measurements', 'model', 'overall',
    'part_assets', 'parts', 'parts_panel', 'runtime', 'servo_catalog',
    'servo_panel', 'servos', 'shell_collision', 'shell_geometry',
    'shell_inspection', 'shell_panel'))

@lru_cache(maxsize=1)
def catalog():
    return json.loads((ROOT / 'locale_en.json').read_text(encoding='utf-8'))

def translated_tree(source, filename='<editor>'):
    class EnglishText(ast.NodeTransformer):
        def visit_Compare(self, node):
            # This is an asset-name marker, not interface text. Old presets use
            # Chinese names; translating it would misclassify their fur layer.
            if (isinstance(node.left, ast.Constant) and node.left.value == '纤维'
                    and any(isinstance(op, ast.In) for op in node.ops)):
                return node
            return self.generic_visit(node)

        def visit_Constant(self, node):
            if isinstance(node.value, str) and node.value in catalog():
                node.value = catalog()[node.value]
            return node
    return ast.fix_missing_locations(EnglishText().visit(ast.parse(source, filename)))

class EnglishLoader(importlib.abc.Loader):
    def __init__(self, path):
        self.path = path

    def create_module(self, spec):
        return None

    def exec_module(self, module):
        source = self.path.read_text(encoding='utf-8-sig')
        module.__file__ = str(self.path)
        exec(compile(translated_tree(source, str(self.path)), str(self.path), 'exec'), module.__dict__)

class EnglishFinder(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname not in MODULES:
            return None
        source = ROOT / (fullname + '.py')
        return importlib.util.spec_from_file_location(fullname, source, loader=EnglishLoader(source))

def install():
    """Call before importing the editor. Chinese and English run in separate processes."""
    if any(isinstance(finder, EnglishFinder) for finder in sys.meta_path):
        return
    loaded = MODULES.intersection(sys.modules)
    if loaded:
        raise RuntimeError('Start English mode in a fresh process; already loaded: ' + ', '.join(sorted(loaded)))
    sys.meta_path.insert(0, EnglishFinder())
