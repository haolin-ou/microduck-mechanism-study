"""Run only recovered tests that use temporary/synthetic fixtures, not D:/Microduck."""
from pathlib import Path
import hashlib
import json
import sys
import unittest

ROOT = Path(__file__).resolve().parent
for row in json.loads((ROOT / 'editor-source-manifest.json').read_text()):
    assert hashlib.sha256((ROOT / row['path']).read_bytes()).hexdigest() == row['sha256'], row['path']
sys.path.insert(0, str(ROOT / 'model_editor'))

SELECTED = {
    'test_model.ModelTests': ['test_validation_and_schema_versioned_preset_round_trip'],
    'test_appearance.AppearanceTests': [
        'test_colored_preset_round_trip_and_legacy_original_colors',
        'test_invalid_colors_rejected_before_writing_preset_or_scene'],
    'test_parts.PartsTests': [
        'test_new_parts_have_unique_ids_valid_defaults_and_independent_vectors',
        'test_validation_rejects_bad_types_unknown_fields_and_unsafe_ids',
        'test_wing_mass_and_inertia_are_exact_and_add_no_coordinates',
        'test_fixed_accessory_follows_rotated_parent_and_uses_degree_rotation',
        'test_shell_is_five_nonoverlapping_walls_with_volume_weighted_mass',
        'test_shell_cavity_and_bottom_are_open_but_walls_collide',
        'test_collision_disabled_preserves_every_gram_and_inertia',
        'test_imported_stl_is_centered_scaled_copied_and_uses_box_inertia',
        'test_stl_dimensions_obey_explicit_units',
        'test_malformed_and_degenerate_meshes_are_rejected',
        'test_missing_parent_and_duplicate_generated_body_fail_without_mutation'],
    'test_shell_geometry.ShellGeometryTests': [
        'test_decoration_records_world_origin_in_rotated_parent_coordinates',
        'test_absolute_scaling_preserves_other_fields_and_non_shell_parts',
        'test_global_scale_scales_world_positions_but_region_scale_uses_attachment',
        'test_redecorating_preserves_original_reference_and_settings',
        'test_metadata_survives_preset_save_load_without_aliasing',
        'test_invalid_shell_metadata_and_percentages_are_rejected',
        'test_visual_shell_supports_maximum_proportions_with_bounded_references',
        'test_enlarged_size_limit_cannot_be_used_without_valid_visual_shell_metadata',
        'test_visual_geom_lookup_excludes_collision_and_unrelated_accessories',
        'test_robot_regions_follow_head_and_leg_ancestry',
        'test_bounds_use_transformed_mesh_vertices_and_rotated_primitives'],
}
names = [group + '.' + method for group, methods in SELECTED.items() for method in methods]
suite = unittest.defaultTestLoader.loadTestsFromNames(names)
result = unittest.TextTestRunner(verbosity=2).run(suite)
summary = {'selected_tests': names, 'tests_run': result.testsRun, 'failures': len(result.failures),
           'errors': len(result.errors), 'skipped': len(result.skipped),
           'source_hashes_verified': 44, 'scope': 'Synthetic fixtures and preset validation only; no full robot, GUI, policy, training or hardware validation.'}
print(json.dumps(summary, indent=2))
sys.exit(0 if result.wasSuccessful() and result.testsRun == 25 and not result.skipped else 1)
