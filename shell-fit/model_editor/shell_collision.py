"""Triangle-surface interference checks for exported editor poses.

Run inside Blender (no scene creation required)::
    blender --background --factory-startup --disable-autoexec \
        --python shell_collision.py -- snapshots.json result.json

Input vertices are world coordinates in metres. Each pose has ``name`` and
``meshes``; a mesh has id/name/region/kind/parent/layer/vertices/faces. Vertices
and faces may be inline arrays or keys in the optional top-level ``arrays_file``
NPZ archive. The archive path is relative to the JSON file. Fur is decorative
and excluded. Shells attached to the same parent are intentionally not compared.

A crossing is an actual non-coplanar triangle intersection reported by Blender's
BVH, not convex-hull or AABB overlap. A contained robot is therefore permitted.
Clearances are bidirectional vertex/face-centroid samples, not exact minima.
"""
from collections import OrderedDict
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree


_STATUS_RANK = {"clear": 0, "near": 1, "crossing": 2}
_DEFAULT_REGIONS = ("head", "torso", "legs")
_CONTACT_LIMIT = 24
_GEOMETRY_CACHE_FACE_LIMIT = 1_000_000


def _status(values):
    return max(values, key=_STATUS_RANK.get, default="clear")


def _indices(length, count):
    if length <= count:
        return np.arange(length, dtype=np.int64)
    return np.linspace(0, length - 1, count, dtype=np.int64)


def _array(value, arrays, dtype):
    if isinstance(value, str):
        if arrays is None or value not in arrays:
            raise ValueError(f"Missing NPZ array: {value}")
        value = arrays[value]
    return np.ascontiguousarray(value, dtype=dtype)


class _Geometry:
    def __init__(self, vertices, faces, sample_limit):
        self.vertices = vertices
        # Degenerate triangles have no rigid surface and break nearest queries.
        edges_a = vertices[faces[:, 1]] - vertices[faces[:, 0]]
        edges_b = vertices[faces[:, 2]] - vertices[faces[:, 0]]
        valid = np.linalg.norm(np.cross(edges_a, edges_b), axis=1) > 1e-16
        self.degenerate_triangles = int(len(faces) - np.count_nonzero(valid))
        self.faces = faces[valid]
        if not len(self.faces):
            raise ValueError("Mesh has no non-degenerate triangles")
        referenced = np.unique(self.faces)
        surface_vertices = vertices[referenced]
        self.surface_vertices = surface_vertices
        self.lower = surface_vertices.min(axis=0)
        self.upper = surface_vertices.max(axis=0)
        self.bvh = BVHTree.FromPolygons(vertices.tolist(), self.faces.tolist(),
                                        all_triangles=True, epsilon=0.0)
        vertex_samples = surface_vertices[_indices(len(surface_vertices), sample_limit)]
        face_samples = self.faces[_indices(len(self.faces), sample_limit)]
        centroids = vertices[face_samples].mean(axis=1)
        self.samples = np.concatenate((vertex_samples, centroids))


def _mesh(raw, arrays, cache, counters, sample_limit):
    identifier = str(raw.get("id", raw.get("name", "mesh")))
    vertices = _array(raw["vertices"], arrays, np.float64)
    raw_faces = _array(raw["faces"], arrays, np.float64)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices):
        raise ValueError(f"{identifier}: vertices must be a nonempty Nx3 array")
    if not np.isfinite(vertices).all():
        raise ValueError(f"{identifier}: vertices must be finite")
    if raw_faces.ndim != 2 or raw_faces.shape[1] != 3 or not len(raw_faces):
        raise ValueError(f"{identifier}: faces must be a nonempty Mx3 triangle array")
    if (not np.isfinite(raw_faces).all() or np.any(raw_faces != np.floor(raw_faces))
            or raw_faces.min() < 0 or raw_faces.max() >= len(vertices)):
        raise ValueError(f"{identifier}: face indices must be integers within the vertices array")
    faces = np.ascontiguousarray(raw_faces, dtype=np.int32)
    digest = hashlib.blake2b(digest_size=16)
    digest.update(vertices.tobytes())
    digest.update(faces.tobytes())
    key = digest.digest()
    geometry = cache.get(key)
    if geometry is None:
        geometry = _Geometry(vertices, faces, sample_limit)
        cache[key] = geometry
        counters["bvh_builds"] += 1
        counters["cached_faces"] += len(geometry.faces)
        while counters["cached_faces"] > _GEOMETRY_CACHE_FACE_LIMIT and len(cache) > 1:
            _, discarded = cache.popitem(last=False)
            counters["cached_faces"] -= len(discarded.faces)
    else:
        cache.move_to_end(key)
        counters["bvh_cache_hits"] += 1
    return dict(id=identifier, name=str(raw.get("name", identifier)),
                kind=raw.get("kind", "shell"), region=str(raw.get("region", "unknown")),
                parent=raw.get("parent"), geometry=geometry, geometry_key=key)


def _aabb_distance(a, b):
    separation = np.maximum(0.0, np.maximum(a.lower - b.upper, b.lower - a.upper))
    return float(np.linalg.norm(separation))


def _point_in_triangle(point, triangle):
    edge_a = triangle[1] - triangle[0]
    edge_b = triangle[2] - triangle[0]
    offset = point - triangle[0]
    aa, ab, bb = np.dot(edge_a, edge_a), np.dot(edge_a, edge_b), np.dot(edge_b, edge_b)
    denominator = aa * bb - ab * ab
    if denominator <= 1e-32:
        return False
    oa, ob = np.dot(offset, edge_a), np.dot(offset, edge_b)
    u = (bb * oa - ab * ob) / denominator
    v = (aa * ob - ab * oa) / denominator
    return u >= -1e-7 and v >= -1e-7 and u + v <= 1.0000001


def _triangle_contact(a, b):
    """A point on the intersection segment, rather than triangle centroids."""
    found = []
    for source, target in ((a, b), (b, a)):
        normal = np.cross(target[1] - target[0], target[2] - target[0])
        magnitude = np.linalg.norm(normal)
        if magnitude <= 1e-16:
            continue
        normal /= magnitude
        distances = (source - target[0]) @ normal
        for i in range(3):
            j = (i + 1) % 3
            denominator = distances[i] - distances[j]
            if abs(denominator) > 1e-14:
                t = distances[i] / denominator
                if -1e-7 <= t <= 1.0000001:
                    point = source[i] + t * (source[j] - source[i])
                    if _point_in_triangle(point, target):
                        found.append(point)
            elif abs(distances[i]) <= 1e-9 and _point_in_triangle(source[i], target):
                found.append(source[i])
    if not found:
        return None
    return np.mean(found, axis=0).tolist()


def _crossing_contacts(a, b, overlaps):
    contacts = []
    for index in _indices(len(overlaps), _CONTACT_LIMIT * 3):
        face_a, face_b = overlaps[int(index)]
        point = _triangle_contact(a.vertices[a.faces[face_a]], b.vertices[b.faces[face_b]])
        if point is not None and not any(np.linalg.norm(np.asarray(point) - old) < 1e-5 for old in contacts):
            contacts.append(point)
            if len(contacts) >= _CONTACT_LIMIT:
                break
    return contacts


def _sample_clearance(a, b):
    best = math.inf
    closest_points = None
    for source, target in ((a, b), (b, a)):
        for point in source.samples:
            nearest, _, _, distance = target.bvh.find_nearest(Vector(point))
            if nearest is not None and distance < best:
                best = float(distance)
                closest_points = [point.tolist(), list(nearest)]
    return best, closest_points


def _geometry_pair(a, b, clearance_m):
    overlaps = a.bvh.overlap(b.bvh)
    if overlaps:
        return dict(status="crossing", triangle_pair_count=len(overlaps),
                    contacts=_crossing_contacts(a, b, overlaps),
                    sampled_clearance_mm=0.0, clearance_method="triangle_surface_intersection",
                    clearance_is_upper_bound=False, clearance_sample_count=0,
                    nearest_points=None)
    distance, points = _sample_clearance(a, b)
    near = distance <= clearance_m + 1e-9
    return dict(status="near" if near else "clear", triangle_pair_count=0,
                contacts=[np.mean(points, axis=0).tolist()] if near and points else [],
                sampled_clearance_mm=distance * 1000.0 if math.isfinite(distance) else None,
                clearance_method="bidirectional_vertex_and_centroid_samples", nearest_points=points,
                clearance_is_upper_bound=True, clearance_sample_count=len(a.samples) + len(b.samples))


def _candidate_pairs(meshes):
    robots = [mesh for mesh in meshes if mesh["kind"] == "robot"]
    shells = [mesh for mesh in meshes if mesh["kind"] == "shell"]
    for robot in robots:
        for shell in shells:
            yield robot, shell, "robot-shell", sorted(set((robot["region"], shell["region"])))
    for i, a in enumerate(shells):
        for b in shells[i + 1:]:
            # Unknown parents are not assumed to be the same attachment.
            if a["parent"] is not None and a["parent"] == b["parent"]:
                continue
            yield a, b, "shell-shell", sorted(set((a["region"], b["region"])))


def _envelope_exposure(meshes):
    """Prove only that sampled vertices exceed the selected outer AABB limits.

    Every robot region uses the union of all available shell-region AABBs.
    A region must still have its own shell before exposure can be assessed.
    The union of regional AABBs overestimates the actual shell surface envelope.
    A point outside that union is definitely outside these bounds; a point inside
    may still lie outside the shell, in a hole, or in intersecting shell material.
    """
    robots = [mesh for mesh in meshes if mesh["kind"] == "robot"]
    shells = [mesh for mesh in meshes if mesh["kind"] == "shell"]
    shell_regions = {mesh["region"] for mesh in shells}
    bounds = {}
    for region in shell_regions:
        selected = [mesh["geometry"] for mesh in shells if mesh["region"] == region]
        bounds[region] = (np.min([geometry.lower for geometry in selected], axis=0),
                          np.max([geometry.upper for geometry in selected], axis=0))
    result = {}
    for region in sorted(set(_DEFAULT_REGIONS).union(mesh["region"] for mesh in robots)):
        target_regions = [name for name in _DEFAULT_REGIONS if name in bounds]
        target_regions.extend(sorted(set(bounds).difference(_DEFAULT_REGIONS)))
        own_region_shell_present = region in bounds
        boxes = [dict(region=target, lower=bounds[target][0].tolist(), upper=bounds[target][1].tolist())
                 for target in target_regions if target in bounds]
        selected_robots = [mesh for mesh in robots if mesh["region"] == region]
        sample_count = 0
        outside_sample_count = 0
        exposed_robot_ids = []
        outside_points = []
        max_excess = 0.0
        for robot in selected_robots:
            vertices = robot["geometry"].surface_vertices
            samples = vertices[_indices(len(vertices), 256)]
            sample_count += len(samples)
            if not boxes or not own_region_shell_present:
                continue
            distances = []
            for box in boxes:
                separation = np.maximum(0.0, np.maximum(np.asarray(box["lower"]) - samples,
                                                        samples - np.asarray(box["upper"])))
                distances.append(np.linalg.norm(separation, axis=1))
            nearest_box_distance = np.min(distances, axis=0)
            outside = nearest_box_distance > 1e-9
            outside_sample_count += int(np.count_nonzero(outside))
            if np.any(outside):
                exposed_robot_ids.append(robot["id"])
                max_excess = max(max_excess, float(np.max(nearest_box_distance)))
                outside_points.extend((float(distance), point.tolist())
                                      for distance, point in zip(nearest_box_distance[outside], samples[outside]))
        available = bool(own_region_shell_present and selected_robots)
        outside_points.sort(key=lambda item: item[0], reverse=True)
        result[region] = dict(method="axis_aligned_envelope_only", counts_are_sampled=True,
            sample_count=sample_count, outside_sample_count=outside_sample_count,
            max_excess_mm=max_excess * 1000.0 if available else None,
            contacts=[point for _, point in outside_points[:20]], exposed_robot_ids=exposed_robot_ids,
            envelope_boxes=boxes, target_regions=target_regions, proves_containment=False,
            status=("exposed" if outside_sample_count else "no_sample_exposure") if available else "unavailable",
            unavailable_reason=None if available else ("no_region_shell" if not own_region_shell_present else "no_robot_meshes"),
            required_region_shell_present=own_region_shell_present,
            max_samples_per_robot_geometry=256)
    return result


def _region_summary(pairs, names):
    result = {}
    for region in sorted(set(_DEFAULT_REGIONS).union(names)):
        selected = [pair for pair in pairs if region in pair["regions"]]
        result[region] = dict(status=_status(pair["status"] for pair in selected),
            crossing_pairs=sum(pair["status"] == "crossing" for pair in selected),
            near_pairs=sum(pair["status"] == "near" for pair in selected),
            contacts=[point for pair in selected for point in pair["contacts"]][:_CONTACT_LIMIT * 4])
    return result


def analyze_data(data, arrays=None):
    """Analyze a decoded snapshot; optional arrays maps NPZ names to arrays."""
    started = time.perf_counter()
    clearance_mm = float(data.get("clearance_mm", 2.0))
    if not math.isfinite(clearance_mm) or clearance_mm < 0:
        raise ValueError("clearance_mm must be finite and nonnegative")
    sample_limit = int(data.get("clearance_samples_per_mesh", 128))
    if not 1 <= sample_limit <= 4096:
        raise ValueError("clearance_samples_per_mesh must be between 1 and 4096")
    if not isinstance(data.get("poses"), list) or not data["poses"]:
        raise ValueError("At least one pose is required")
    cache = OrderedDict()
    pair_cache = {}
    counters = dict(bvh_builds=0, bvh_cache_hits=0, pair_cache_hits=0, cached_faces=0)
    poses = []
    all_pairs = []
    all_regions = set(_DEFAULT_REGIONS)
    for pose_index, raw_pose in enumerate(data["poses"]):
        raw_meshes = raw_pose.get("meshes", [])
        if not isinstance(raw_meshes, list):
            raise ValueError("pose meshes must be a list")
        rigid = [raw for raw in raw_meshes if raw.get("layer") != "fur"]
        for raw in rigid:
            if raw.get("kind", "shell") not in ("robot", "shell"):
                raise ValueError("mesh kind must be robot or shell")
        meshes = [_mesh(raw, arrays, cache, counters, sample_limit) for raw in rigid]
        identifiers = [mesh["id"] for mesh in meshes]
        if len(set(identifiers)) != len(identifiers):
            raise ValueError("Mesh ids must be unique within each pose")
        pairs = []
        checked = 0
        skipped = 0
        region_names = {mesh["region"] for mesh in meshes if mesh["kind"] == "shell"}
        all_regions.update(region_names)
        for a, b, pair_type, regions in _candidate_pairs(meshes):
            geometry_a, geometry_b = a["geometry"], b["geometry"]
            if _aabb_distance(geometry_a, geometry_b) > clearance_mm / 1000.0 + 1e-9:
                skipped += 1
                continue
            checked += 1
            key = (a["geometry_key"], b["geometry_key"])
            if key in pair_cache:
                geometric = pair_cache[key]
                counters["pair_cache_hits"] += 1
            else:
                geometric = _geometry_pair(geometry_a, geometry_b, clearance_mm / 1000.0)
                pair_cache[key] = geometric
            pair = dict(a_id=a["id"], b_id=b["id"], a_name=a["name"], b_name=b["name"],
                        a_kind=a["kind"], b_kind=b["kind"], a_region=a["region"], b_region=b["region"],
                        pair_type=pair_type, regions=regions, **geometric)
            pairs.append(pair)
        poses.append(dict(name=str(raw_pose.get("name", f"pose_{pose_index}")),
                          status=_status(pair["status"] for pair in pairs), pairs=pairs,
                          regions=_region_summary(pairs, region_names), envelope_exposure=_envelope_exposure(meshes),
                          checked_pairs=checked,
                          broad_phase_skipped_pairs=skipped, ignored_fur_meshes=len(raw_meshes) - len(rigid),
                          rigid_meshes=len(meshes),
                          degenerate_triangles_skipped=sum(mesh["geometry"].degenerate_triangles for mesh in meshes)))
        all_pairs.extend(pairs)
    worst_pose_index = max(range(len(poses)), key=lambda index: (
        _STATUS_RANK[poses[index]["status"]],
        sum(pair["status"] == "crossing" for pair in poses[index]["pairs"]),
        sum(pair["status"] == "near" for pair in poses[index]["pairs"])))
    return dict(schema_version=1, units="metres", clearance_mm=clearance_mm,
                poses=poses, regions=_region_summary(all_pairs, all_regions),
                summary=dict(status=_status(pose["status"] for pose in poses),
                    poses_checked=len(poses), worst_pose=poses[worst_pose_index]["name"],
                    worst_pose_index=worst_pose_index, crossing_pairs=sum(pair["status"] == "crossing" for pair in all_pairs),
                    near_pairs=sum(pair["status"] == "near" for pair in all_pairs)),
                stats=dict(bvh_builds=counters["bvh_builds"], bvh_cache_hits=counters["bvh_cache_hits"],
                           pair_cache_hits=counters["pair_cache_hits"], elapsed_seconds=round(time.perf_counter() - started, 3)),
                limitations=[
                    "Only the supplied discrete poses are checked; motion between poses is not certified.",
                    "Clearances sample vertices and face centroids in both directions; reported distances are upper bounds, not exact global minima. A clear sample does not certify the clearance threshold everywhere.",
                    "Crossings use actual non-coplanar triangle surfaces. Coplanar or tangent contact may only appear as sampled near contact.",
                    "Containment without surface intersection is permitted; shell thickness, soft-material compression, and manufacturing tolerances are not inferred.",
                    "Decorative fur and shell-shell pairs sharing an attachment parent are excluded.",
                    "Envelope exposure samples at most 256 surface vertices per robot geometry against the union of all available rigid shell-region AABBs. Only points outside every box prove sampled exposure beyond the whole-shell bounds. A missing own-region shell makes exposure unavailable. Points inside any box do not prove full containment, fit, shell continuity, or sufficient clearance. Counts are sampled, not full-mesh counts."])


def analyze(snapshot_path, output_path):
    """Read JSON/optional NPZ, write a JSON report, and return that report."""
    snapshot_path = Path(snapshot_path)
    data = json.loads(snapshot_path.read_text(encoding="utf-8-sig"))
    arrays_path = data.get("arrays_file")
    if arrays_path:
        with np.load(snapshot_path.parent / arrays_path, allow_pickle=False) as arrays:
            result = analyze_data(data, arrays)
    else:
        result = analyze_data(data)
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    return result


def main():
    arguments = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    if len(arguments) != 2:
        raise SystemExit("usage: blender --background --python shell_collision.py -- snapshots.json result.json")
    result = analyze(arguments[0], arguments[1])
    print(json.dumps(dict(output=str(Path(arguments[1]).resolve()), **result["summary"], stats=result["stats"])))


if __name__ == "__main__":
    main()
