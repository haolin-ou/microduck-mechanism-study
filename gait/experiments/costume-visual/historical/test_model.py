"""Regression tests for a display-only chick costume on the real Microduck."""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import io
import json
from pathlib import Path
import sys
import time
import unittest
import xml.etree.ElementTree as ET

sys.path.insert(0, "D:/Microduck")
import mujoco
import numpy as np
from duck_sim import DEFAULT_SCENE, Simulation

ROOT = Path(__file__).resolve().parent
COSTUME_SCENE = ROOT / "model/scene.xml"
COSTUME_ROBOT = ROOT / "model/robot.xml"
REPORT = {}


def named(model, kind, index):
    return mujoco.mj_id2name(model, kind, int(index))


def is_costume(name):
    return (name or "").startswith(("chick_", "shark_"))


def collision_geometry(model):
    indices = np.flatnonzero((model.geom_contype != 0) | (model.geom_conaffinity != 0))
    signatures = []
    for index in indices:
        mesh = (named(model, mujoco.mjtObj.mjOBJ_MESH, model.geom_dataid[index])
                if model.geom_type[index] == mujoco.mjtGeom.mjGEOM_MESH else None)
        signatures.append((named(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[index]),
                           named(model, mujoco.mjtObj.mjOBJ_GEOM, index), mesh,
                           int(model.geom_type[index])))
    return indices, signatures


class ChickCostumeTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(COSTUME_SCENE.is_file(), "Generate chick_costume/model/scene.xml first.")
        self.assertTrue(COSTUME_ROBOT.is_file(), "The costume needs its generated robot.xml.")

    def models(self):
        return (mujoco.MjModel.from_xml_path(str(DEFAULT_SCENE)),
                mujoco.MjModel.from_xml_path(str(COSTUME_SCENE)))

    def test_costume_additions_have_no_mass_or_contacts(self):
        source_scene = ET.parse(DEFAULT_SCENE).getroot()
        source_robot = DEFAULT_SCENE.parent / source_scene.find("include").get("file")
        original = ET.parse(source_robot).getroot()
        costume = ET.parse(COSTUME_ROBOT).getroot()
        inertials = lambda tree: {
            body.get("name"): dict(body.find("inertial").attrib)
            for body in tree.findall(".//body") if body.find("inertial") is not None}
        self.assertEqual(inertials(original), inertials(costume))
        additions = [(body.get("name"), geom)
                     for body in costume.findall(".//body") for geom in body.findall("geom")
                     if is_costume(geom.get("name"))]
        self.assertTrue(additions, "The scene must contain the chick costume.")
        self.assertTrue(any(geom.get("name").startswith("chick_") for _, geom in additions))
        self.assertEqual({body for body, _ in additions},
                         {"jaw_soft", "trunk_base", "ankle_left", "ankle_right"})
        for body, geom in additions:
            with self.subTest(body=body, geom=geom.get("name")):
                self.assertEqual(float(geom.get("density", "nan")), 0.)
                self.assertEqual(int(geom.get("contype", "-1")), 0)
                self.assertEqual(int(geom.get("conaffinity", "-1")), 0)
                self.assertEqual(int(geom.get("group", "-1")),
                                 4 if geom.get("name").startswith("chick_") else 5)
        original_model, model = self.models()
        extra_ids = [index for index in range(model.ngeom)
                     if is_costume(named(model, mujoco.mjtObj.mjOBJ_GEOM, index))]
        self.assertEqual(model.ngeom - original_model.ngeom, len(extra_ids))
        self.assertEqual(len(extra_ids), len(additions))
        for index in extra_ids:
            self.assertEqual(model.geom_contype[index], 0)
            self.assertEqual(model.geom_conaffinity[index], 0)
        REPORT["costume_geom_count"] = len(extra_ids)

    def test_body_joint_and_actuator_physics_are_unchanged(self):
        original, costume = self.models()
        for count in ("nq", "nv", "nu", "nbody", "njnt", "neq", "nsensor", "nsite", "ntendon"):
            self.assertEqual(getattr(original, count), getattr(costume, count), count)
        for kind, count in ((mujoco.mjtObj.mjOBJ_BODY, original.nbody),
                            (mujoco.mjtObj.mjOBJ_JOINT, original.njnt),
                            (mujoco.mjtObj.mjOBJ_ACTUATOR, original.nu)):
            self.assertEqual([named(original, kind, i) for i in range(count)],
                             [named(costume, kind, i) for i in range(count)])
        fields = (
            "qpos0", "body_mass", "body_inertia", "body_pos", "body_quat",
            "body_ipos", "body_iquat", "body_parentid", "body_dofnum", "body_dofadr",
            "body_gravcomp", "dof_armature", "dof_damping", "dof_frictionloss",
            "jnt_type", "jnt_qposadr", "jnt_dofadr", "jnt_bodyid", "jnt_pos",
            "jnt_axis", "jnt_range", "jnt_stiffness", "jnt_limited", "jnt_margin",
            "actuator_trntype", "actuator_trnid", "actuator_dyntype",
            "actuator_gaintype", "actuator_biastype", "actuator_dynprm",
            "actuator_gainprm", "actuator_biasprm", "actuator_gear",
            "actuator_ctrlrange", "actuator_forcerange", "actuator_actrange",
            "actuator_ctrllimited", "actuator_forcelimited", "actuator_actlimited",
            "eq_type", "eq_obj1id", "eq_obj2id", "eq_data", "eq_solref", "eq_solimp",
            "key_qpos", "key_qvel", "key_ctrl",
        )
        for field in fields:
            with self.subTest(field=field):
                np.testing.assert_allclose(getattr(costume, field), getattr(original, field),
                                           rtol=0, atol=1e-14, err_msg=field)
        for field in ("gravity", "timestep", "integrator", "solver", "iterations", "tolerance",
                      "cone", "jacobian", "enableflags", "disableflags"):
            np.testing.assert_array_equal(getattr(costume.opt, field), getattr(original.opt, field))
        REPORT["body_mass_kg"] = float(np.sum(costume.body_mass))
        REPORT["physics_counts"] = {name: int(getattr(costume, name))
                                    for name in ("nq", "nv", "nu", "nbody", "njnt")}

    def test_original_collision_geometry_and_parameters_are_unchanged(self):
        original, costume = self.models()
        original_ids, original_signatures = collision_geometry(original)
        costume_ids, costume_signatures = collision_geometry(costume)
        self.assertTrue(original_signatures)
        self.assertEqual(costume_signatures, original_signatures)
        for field in ("geom_pos", "geom_quat", "geom_size", "geom_friction", "geom_solmix",
                      "geom_solref", "geom_solimp", "geom_margin", "geom_gap", "geom_condim",
                      "geom_contype", "geom_conaffinity", "geom_priority"):
            with self.subTest(field=field):
                np.testing.assert_allclose(getattr(costume, field)[costume_ids],
                                           getattr(original, field)[original_ids],
                                           rtol=0, atol=1e-14, err_msg=field)
        for original_id, costume_id in zip(original_ids, costume_ids):
            if original.geom_type[original_id] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            old_mesh, new_mesh = int(original.geom_dataid[original_id]), int(costume.geom_dataid[costume_id])
            for field, address, count in (("mesh_vert", "mesh_vertadr", "mesh_vertnum"),
                                          ("mesh_face", "mesh_faceadr", "mesh_facenum")):
                old_start, new_start = getattr(original, address)[old_mesh], getattr(costume, address)[new_mesh]
                old_count, new_count = getattr(original, count)[old_mesh], getattr(costume, count)[new_mesh]
                self.assertEqual(old_count, new_count)
                np.testing.assert_array_equal(getattr(original, field)[old_start:old_start + old_count],
                                              getattr(costume, field)[new_start:new_start + new_count])
        REPORT["collision_geom_count"] = len(original_ids)

    def test_original_geom_groups_only_hide_noncolliding_cosmetics(self):
        original, costume = self.models()
        costume_ids = [i for i in range(costume.ngeom)
                       if not is_costume(named(costume, mujoco.mjtObj.mjOBJ_GEOM, i))]
        self.assertEqual(len(costume_ids), original.ngeom)
        for old_id, new_id in enumerate(costume_ids):
            with self.subTest(geom=old_id):
                self.assertEqual(named(original, mujoco.mjtObj.mjOBJ_GEOM, old_id),
                                 named(costume, mujoco.mjtObj.mjOBJ_GEOM, new_id))
                self.assertEqual(original.geom_bodyid[old_id], costume.geom_bodyid[new_id])
                self.assertEqual(original.geom_type[old_id], costume.geom_type[new_id])
                if original.geom_group[old_id] != costume.geom_group[new_id]:
                    self.assertEqual(original.geom_group[old_id], 2)
                    self.assertEqual(costume.geom_group[new_id], 1)
                    self.assertEqual(original.geom_contype[old_id], 0)
                    self.assertEqual(original.geom_conaffinity[old_id], 0)

    def test_eighteen_second_settle_walk_stop_matches_original(self):
        with contextlib.redirect_stdout(io.StringIO()):
            original = Simulation(posture="tempo")
            costume = Simulation(scene=COSTUME_SCENE, posture="tempo")
            phases = (("settle", (0, 0, 0), 2.), ("walk", (.4, 0, 0), 12.),
                      ("stop", (0, 0, 0), 4.))
            min_uprightness, max_qpos_error, max_qvel_error = 1., 0., 0.
            phase_reports = []
            for phase, command, duration in phases:
                start_xy = costume.data.qpos[:2].copy()
                for _ in range(round(duration / original.control_dt)):
                    original.step(command)
                    costume.step(command)
                    max_qpos_error = max(max_qpos_error, float(np.max(np.abs(costume.data.qpos - original.data.qpos))))
                    max_qvel_error = max(max_qvel_error, float(np.max(np.abs(costume.data.qvel - original.data.qvel))))
                    np.testing.assert_allclose(costume.data.qpos, original.data.qpos, rtol=0, atol=1e-8)
                    np.testing.assert_allclose(costume.data.qvel, original.data.qvel, rtol=0, atol=1e-7)
                    min_uprightness = min(min_uprightness, costume.uprightness())
                    self.assertGreater(costume.uprightness(), .96)
                phase_reports.append({"phase": phase, "duration_s": duration,
                                      "displacement_xy_m": (costume.data.qpos[:2] - start_xy).tolist()})
            self.assertGreater(phase_reports[1]["displacement_xy_m"][0], .5)
            stop_speed = float(np.linalg.norm(costume.data.qvel[:2]))
            self.assertLess(stop_speed, .02)
            REPORT["rollout"] = {"phases": phase_reports, "steps_per_model": 900,
                                 "minimum_uprightness": min_uprightness,
                                 "max_qpos_absolute_error": max_qpos_error,
                                 "max_qvel_absolute_error": max_qvel_error,
                                 "stopped_speed_m_s": stop_speed,
                                 "simulation_time_s": float(costume.data.time)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, help="Write JSON regression evidence.")
    args = parser.parse_args()
    started = time.perf_counter()
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(ChickCostumeTests))
    if args.report:
        REPORT.update({"passed": result.wasSuccessful(), "tests_run": result.testsRun,
                       "failures": len(result.failures), "errors": len(result.errors),
                       "elapsed_seconds": time.perf_counter() - started,
                       "mujoco_version": mujoco.__version__, "baseline_scene": str(DEFAULT_SCENE),
                       "costume_scene": str(COSTUME_SCENE),
                       "scope": "Visual costume only; no cloth, added load, or costume contact model.",
                       "model_sha256": {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                                        for p in (COSTUME_SCENE, COSTUME_ROBOT) if p.is_file()}})
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(json.dumps(REPORT, indent=2) + "\n", encoding="utf-8")
    sys.exit(0 if result.wasSuccessful() else 1)

