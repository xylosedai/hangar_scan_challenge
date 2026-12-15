
import numpy as np
import open3d as o3d
from simulation.lidar import range_noise_sigma


# Cache acceleration structures so the hangar and object meshes are not
# rebuilt for every camera capture.
_SCENE_CACHE = {}


def _get_scene(mesh):
    key = id(mesh)

    cached = _SCENE_CACHE.get(key)
    if cached is not None and cached[0] is mesh:
        return cached[1]

    vertices = np.asarray(mesh.vertices, dtype=np.float32)
    triangles = np.asarray(mesh.faces, dtype=np.int32)

    triangle_mesh = o3d.t.geometry.TriangleMesh(
        o3d.core.Tensor(vertices, dtype=o3d.core.Dtype.Float32),
        o3d.core.Tensor(triangles, dtype=o3d.core.Dtype.Int32),
    )

    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(triangle_mesh)

    _SCENE_CACHE[key] = (mesh, scene)
    return scene


def _nearest_mesh_hits(mesh, origins, directions, max_range):
    """Return nearest hit point, distance, and triangle ID for each ray."""

    origins = np.asarray(origins, dtype=np.float32)
    directions = np.asarray(directions, dtype=np.float32)

    # Open3D's hit distance is measured along the ray direction.
    # Normalize directions so t_hit is a distance in meters.
    lengths = np.linalg.norm(directions, axis=1)
    valid_directions = lengths > 0

    normalized = np.zeros_like(directions)
    normalized[valid_directions] = (
        directions[valid_directions] / lengths[valid_directions, None]
    )

    rays = np.concatenate([origins, normalized], axis=1)
    ray_tensor = o3d.core.Tensor(rays, dtype=o3d.core.Dtype.Float32)

    result = _get_scene(mesh).cast_rays(ray_tensor)

    distances = result["t_hit"].numpy()
    face_ids = result["primitive_ids"].numpy().astype(np.int64)

    valid = (
        np.isfinite(distances)
        & (distances <= max_range)
        & valid_directions
        & (face_ids != 4294967295)
    )

    distances = np.where(valid, distances, np.inf)
    face_ids = np.where(valid, face_ids, -1)

    points = np.full((len(origins), 3), np.nan, dtype=np.float32)
    hit_ids = np.flatnonzero(valid)

    points[hit_ids] = (
        origins[hit_ids]
        + normalized[hit_ids] * distances[hit_ids, None]
    )

    return points, distances, face_ids


def simulate_depth_capture(object_mesh, hangar_mesh, origins, directions, spec, rng):
    """Simulate visible object returns and retain the hit triangle IDs."""

    obj_points, obj_dist, obj_faces = _nearest_mesh_hits(
        object_mesh, origins, directions, spec.max_range_m
    )

    _, hangar_dist, _ = _nearest_mesh_hits(
        hangar_mesh, origins, directions, spec.max_range_m
    )

    visible = (
        np.isfinite(obj_dist)
        & (obj_dist >= spec.min_range_m)
        & (obj_dist < hangar_dist)
    )

    if spec.max_range_detection_probability < 1.0:
        visible_ids = np.flatnonzero(visible)
        normalized_range = np.clip(obj_dist[visible_ids] / spec.max_range_m, 0.0, 1.0)
        # Only the endpoint detection probability is manufacturer-published;
        # this smooth falloff between near range and max range is an assumption.
        probability = 1.0 - (1.0 - spec.max_range_detection_probability) * (
            normalized_range ** spec.detection_probability_falloff_exponent
        )
        detected = rng.random(len(visible_ids)) < probability
        visible[visible_ids[~detected]] = False

    points = obj_points[visible]
    visible_faces = obj_faces[visible]

    if len(points):
        ray_ids = np.flatnonzero(visible)
        range_sigmas = range_noise_sigma(obj_dist[visible], spec)
        noisy_ranges = obj_dist[visible] + rng.normal(0.0, range_sigmas)

        points = (
            origins[ray_ids]
            + directions[ray_ids] * noisy_ranges[:, None]
        )

    return (
        points,
        int(np.count_nonzero(visible)),
        int(len(origins)),
        visible_faces,
    )
