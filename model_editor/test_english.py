"""Localization must not change numeric configuration or original source bytes."""
import ast
import hashlib
import json
from pathlib import Path
import unittest

from english_locale import translated_tree, MODULES, catalog

ROOT = Path(__file__).resolve().parent

class EnglishTests(unittest.TestCase):
    def test_all_chinese_literals_have_translations(self):
        missing = []
        for name in MODULES:
            source = (ROOT / (name + '.py')).read_text(encoding='utf-8-sig')
            tree = translated_tree(source, name)
            compile(tree, name, 'exec')
            for node in ast.walk(tree):
                if isinstance(node, ast.Constant) and isinstance(node.value, str):
                    if node.value != '纤维' and any('\u4e00' <= c <= '\u9fff' for c in node.value):
                        missing.append((name, node.value))
        self.assertEqual(missing, [])

    def test_only_catalog_string_constants_change(self):
        class Normalize(ast.NodeTransformer):
            def visit_Constant(self, node):
                if isinstance(node.value, str) and (node.value in catalog().keys() or node.value in catalog().values()):
                    node.value = '<translated text>'
                return node
        for name in MODULES:
            source = (ROOT / (name + '.py')).read_text(encoding='utf-8-sig')
            self.assertEqual(ast.dump(Normalize().visit(ast.parse(source))),
                             ast.dump(Normalize().visit(translated_tree(source, name))))

    def test_preserved_source_hashes(self):
        manifest = json.loads((ROOT.parent / 'editor-source-manifest.json').read_text())
        for row in manifest:
            self.assertEqual(hashlib.sha256((ROOT.parent / row['path']).read_bytes()).hexdigest(), row['sha256'])

    def test_mode_and_parameter_keys_remain_stable(self):
        source = "MODES = {'慢步频': 'tempo', '原版步态': 'walk'}\nsetting = {'torso_mass_scale': 1.2, 'torso_com_x_mm': 5.0}"
        scope = {}
        exec(compile(translated_tree(source, 'fixture'), 'fixture', 'exec'), scope)
        self.assertEqual(set(scope['MODES'].values()), {'tempo', 'walk'})
        self.assertEqual(scope['setting'], {'torso_mass_scale': 1.2, 'torso_com_x_mm': 5.0})

    def test_chinese_asset_name_marker_is_not_localized(self):
        scope = {'part': {'name': '头部纤维'}}
        exec(compile(translated_tree("layer = 'fur' if '纤维' in part['name'] else 'surface'"), 'fixture', 'exec'), scope)
        self.assertEqual(scope['layer'], 'fur')

if __name__ == '__main__':
    unittest.main()
