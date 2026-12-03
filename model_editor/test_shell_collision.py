"""Geometric regression tests; run with Blender --background --python this_file."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

MODULE_PATH = Path(__file__).with_name("shell_collision.py")
HAS_BLENDER = importlib.util.find_spec("mathutils") is not None
if MODULE_PATH.exists() and HAS_BLENDER:
    spec = importlib.util.spec_from_file_location("shell_collision", MODULE_PATH)
    collision = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(collision)
else:
    collision = None


def mesh(identifier, vertices, faces, kind="shell", parent="body", region="torso", layer="surface"):
    return dict(id=identifier, name=identifier, vertices=vertices, faces=faces,
                kind=kind, parent=parent, region=region, layer=layer)


def cube(identifier, half_size, center=(0, 0, 0), **kwargs):
    points = np.asarray([(x, y, z) for z in (-1, 1) for y in (-1, 1) for x in (-1, 1)], dtype=float)
    points = points * half_size + np.asarray(center)
    faces = [[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6],
             [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3],
             [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]]
    return mesh(identifier, points.tolist(), faces, **kwargs)


@unittest.skipUnless(HAS_BLENDER, "Run collision geometry tests inside Blender")
class CollisionTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(collision, "The requested shell_collision geometry checker is not implemented")

    def analyze(self, *meshes, clearance_mm=2):
        return collision.analyze_data(dict(clearance_mm=clearance_mm,
            poses=[dict(name="test", meshes=list(meshes))]))

    def test_contained_robot_does_not_intersect_shell_surface(self):
        result = self.analyze(cube("robot", .01, kind="robot"), cube("shell", .02))
        self.assertEqual(result["summary"]["status"], "clear")
        self.assertEqual(result["summary"]["crossing_pairs"], 0)

    def test_crossing_surfaces_have_true_world_contact_points(self):
        result = self.analyze(cube("robot", .01, (.015, 0, 0), kind="robot"), cube("shell", .02))
        pair = result["poses"][0]["pairs"][0]
        self.assertEqual(pair["status"], "crossing")
        self.assertGreater(pair["triangle_pair_count"], 0)
        self.assertTrue(pair["contacts"])
        for contact in pair["contacts"]:
            self.assertAlmostEqual(contact[0], .02, places=6)
            self.assertTrue(abs(contact[1]) <= .010001 and abs(contact[2]) <= .010001)
        self.assertEqual(result["regions"]["torso"]["crossing_pairs"], 1)

    def test_disjoint_triangles_with_overlapping_aabbs_are_clear(self):
        a = mesh("robot", [[0,0,0],[2,0,0],[0,2,0]], [[0,1,2]], kind="robot")
        b = mesh("shell", [[1.5,.8,-1],[1.5,.8,1],[1.5,2,1]], [[0,1,2]])
        self.assertEqual(self.analyze(a,b)["summary"]["status"], "clear")

    def test_one_mm_gap_is_near_and_clearance_is_labeled_sampled(self):
        a = mesh("robot", [[0,0,0],[.02,0,0],[0,.02,0]], [[0,1,2]], kind="robot")
        b = mesh("shell", [[0,0,.001],[.02,0,.001],[0,.02,.001]], [[0,1,2]])
        result = self.analyze(a,b)
        pair = result["poses"][0]["pairs"][0]
        self.assertEqual(pair["status"], "near")
        self.assertAlmostEqual(pair["sampled_clearance_mm"], 1, places=5)
        self.assertEqual(pair["clearance_method"], "bidirectional_vertex_and_centroid_samples")
        self.assertEqual(pair["triangle_pair_count"], 0)
        self.assertTrue(pair["clearance_is_upper_bound"])

    def test_far_shell_is_skipped_by_broad_phase(self):
        result = self.analyze(cube("robot", .01, kind="robot"), cube("shell", .02, (1,0,0)))
        self.assertEqual(result["summary"]["status"], "clear")
        self.assertEqual(result["poses"][0]["broad_phase_skipped_pairs"], 1)
        self.assertEqual(result["poses"][0]["pairs"], [])

    def test_fur_is_excluded_from_rigid_checks(self):
        result = self.analyze(cube("robot", .01, (.015,0,0), kind="robot"),
                              cube("fibre", .02, layer="fur"))
        self.assertEqual(result["summary"]["crossing_pairs"], 0)
        self.assertEqual(result["poses"][0]["ignored_fur_meshes"], 1)

    def test_shells_on_different_attachments_are_checked(self):
        result = self.analyze(cube("head", .02, parent="head", region="head"),
                              cube("torso", .02, (.03,0,0), parent="body"))
        self.assertEqual(result["summary"]["crossing_pairs"], 1)
        self.assertEqual(result["poses"][0]["pairs"][0]["pair_type"], "shell-shell")
        self.assertEqual(result["regions"]["head"]["status"], "crossing")
        self.assertEqual(result["regions"]["torso"]["status"], "crossing")

    def test_intentionally_layered_shells_on_same_attachment_are_ignored(self):
        result = self.analyze(cube("surface", .02), cube("detail", .02, (.01,0,0), layer="detail"))
        self.assertEqual(result["poses"][0]["checked_pairs"], 0)
        self.assertEqual(result["summary"]["status"], "clear")

    def test_multiple_poses_are_independent(self):
        robot = cube("robot", .01, kind="robot")
        data = dict(clearance_mm=2, poses=[
            dict(name="clear_pose", meshes=[robot,cube("shell", .02)]),
            dict(name="crossing_pose", meshes=[robot,cube("shell", .02, (.015,0,0))])])
        result = collision.analyze_data(data)
        self.assertEqual([p["status"] for p in result["poses"]], ["clear", "crossing"])
        self.assertEqual(result["summary"]["poses_checked"], 2)
        self.assertEqual(result["summary"]["worst_pose"], "crossing_pose")
        self.assertEqual(result["summary"]["worst_pose_index"], 1)

    def test_repeated_static_pose_reuses_geometry_and_pair_results(self):
        meshes = [cube("robot", .01, kind="robot"), cube("shell", .02)]
        result = collision.analyze_data(dict(poses=[dict(name="a", meshes=meshes),
                                                   dict(name="b", meshes=meshes)]))
        self.assertEqual(result["stats"]["bvh_builds"], 2)
        self.assertEqual(result["stats"]["bvh_cache_hits"], 2)
        self.assertEqual(result["stats"]["pair_cache_hits"], 1)

    def test_exposure_detects_fully_outside_head_without_surface_crossing(self):
        result = self.analyze(cube("robot", .01, (.06,0,0), kind="robot", region="head"),
                              cube("shell", .02, region="head"))
        self.assertEqual(result["summary"]["crossing_pairs"], 0)
        exposure = result["poses"][0].get("envelope_exposure", {}).get("head", {})
        self.assertEqual(exposure.get("status"), "exposed")
        self.assertEqual(exposure["method"], "axis_aligned_envelope_only")
        self.assertEqual(exposure["outside_sample_count"], 8)
        self.assertTrue(exposure["counts_are_sampled"])
        self.assertAlmostEqual(exposure["max_excess_mm"], 50, places=5)
        self.assertEqual(exposure["exposed_robot_ids"], ["robot"])
        self.assertTrue(0 < len(exposure["contacts"]) <= 20)

    def test_inside_envelope_is_not_labeled_as_proven_containment(self):
        result = self.analyze(cube("robot", .01, kind="robot", region="head"),
                              cube("shell", .02, region="head"))
        exposure = result["poses"][0].get("envelope_exposure", {}).get("head", {})
        self.assertEqual(exposure.get("status"), "no_sample_exposure")
        self.assertEqual(exposure["outside_sample_count"], 0)
        self.assertEqual(exposure["max_excess_mm"], 0)
        self.assertFalse(exposure["proves_containment"])

    def test_leg_exposure_accepts_torso_or_leg_envelope_but_not_gap_between(self):
        result = self.analyze(cube("leg_in_torso", .005, kind="robot", region="legs"),
                              cube("leg_in_leg", .005, (0,0,-.06), kind="robot", region="legs"),
                              cube("leg_in_gap", .002, (0,0,-.03), kind="robot", region="legs"),
                              cube("torso_shell", .01, region="torso"),
                              cube("leg_shell", .01, (0,0,-.06), region="legs"))
        exposure = result["poses"][0].get("envelope_exposure", {}).get("legs", {})
        self.assertEqual(exposure.get("outside_sample_count"), 8)
        self.assertEqual(exposure["sample_count"], 24)
        self.assertEqual(exposure["exposed_robot_ids"], ["leg_in_gap"])
        self.assertEqual(len(exposure["envelope_boxes"]), 2)

    def test_exposure_limits_samples_and_contact_markers(self):
        points = []
        for index in range(300):
            x = .04 + index * .00001
            points.extend([[x,0,0], [x,.001,0], [x,0,.001]])
        robot = mesh("dense_robot", points, np.arange(900).reshape(-1,3).tolist(),
                     kind="robot", region="head")
        result = self.analyze(robot, cube("shell", .02, region="head"))
        exposure = result["poses"][0].get("envelope_exposure", {}).get("head", {})
        self.assertEqual(exposure.get("sample_count"), 256)
        self.assertEqual(exposure["outside_sample_count"], 256)
        self.assertEqual(len(exposure["contacts"]), 20)

    def test_head_vertex_inside_torso_shell_is_not_exposed_outside_whole_shell(self):
        result = self.analyze(cube("neck", .005, (0,0,-.05), kind="robot", region="head"),
                              cube("head_shell", .02, region="head"),
                              cube("torso_shell", .02, (0,0,-.05), region="torso"),
                              cube("legs_shell", .02, (0,0,-.12), region="legs"))
        exposure = result["poses"][0]["envelope_exposure"]["head"]
        self.assertEqual(exposure["status"], "no_sample_exposure")
        self.assertEqual(exposure["outside_sample_count"], 0)
        self.assertEqual(exposure["max_excess_mm"], 0)
        self.assertEqual(exposure["target_regions"], ["head", "torso", "legs"])
        self.assertEqual(len(exposure["envelope_boxes"]), 3)
        self.assertFalse(exposure["proves_containment"])

    def test_other_region_envelope_does_not_substitute_for_missing_own_shell(self):
        result = self.analyze(cube("robot_head", .005, kind="robot", region="head"),
                              cube("torso_shell", .02, region="torso"))
        exposure = result["poses"][0]["envelope_exposure"]["head"]
        self.assertEqual(exposure["status"], "unavailable")
        self.assertEqual(exposure.get("unavailable_reason"), "no_region_shell")
        self.assertIsNone(exposure["max_excess_mm"])
        self.assertFalse(exposure["proves_containment"])

    def test_fur_does_not_expand_exposure_envelope(self):
        result = self.analyze(cube("robot", .005, (.05,0,0), kind="robot", region="head"),
                              cube("surface", .02, region="head"),
                              cube("fur", .10, region="head", layer="fur"))
        exposure = result["poses"][0].get("envelope_exposure", {}).get("head", {})
        self.assertEqual(exposure.get("outside_sample_count"), 8)

    def test_exposure_is_unavailable_without_relevant_shell(self):
        result = self.analyze(cube("robot", .01, kind="robot", region="head"),
                              cube("torso_shell", .02, region="torso"))
        exposure = result["poses"][0].get("envelope_exposure", {}).get("head", {})
        self.assertEqual(exposure.get("status"), "unavailable")
        self.assertIsNone(exposure["max_excess_mm"])
        self.assertFalse(exposure["proves_containment"])

    def test_robot_shell_pair_is_filterable_by_both_regions(self):
        result = self.analyze(cube("robot_leg", .01, (.015,0,0), kind="robot", region="legs"),
                              cube("shell_torso", .02, region="torso"))
        pair = result["poses"][0]["pairs"][0]
        self.assertEqual(set(pair["regions"]), {"legs", "torso"})
        self.assertEqual(result["regions"]["legs"]["status"], "crossing")
        self.assertEqual(result["regions"]["torso"]["status"], "crossing")

    def test_npz_array_references_and_output_file(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            robot = cube("robot", .01, kind="robot")
            shell = cube("shell", .02, (.015,0,0))
            np.savez(root / "arrays.npz", robot_v=robot.pop("vertices"), robot_f=robot.pop("faces"),
                     shell_v=shell.pop("vertices"), shell_f=shell.pop("faces"))
            robot.update(vertices="robot_v", faces="robot_f")
            shell.update(vertices="shell_v", faces="shell_f")
            data = dict(arrays_file="arrays.npz", clearance_mm=2,
                        poses=[dict(name="packed", meshes=[robot,shell])])
            (root / "input.json").write_text(json.dumps(data), encoding="utf-8")
            result = collision.analyze(root / "input.json", root / "result.json")
            self.assertEqual(json.loads((root / "result.json").read_text(encoding="utf-8")), result)
            self.assertEqual(result["summary"]["status"], "crossing")

    def test_invalid_indices_are_rejected_instead_of_silent_wraparound(self):
        broken = mesh("broken", [[0,0,0],[1,0,0],[0,1,0]], [[0,1,-1]])
        with self.assertRaisesRegex(ValueError, "face indices"):
            self.analyze(cube("robot", .01, kind="robot"), broken)


if __name__ == "__main__":
    result = unittest.main(argv=[sys.argv[0]], exit=False).result
    if not result.wasSuccessful():
        raise SystemExit(1)
