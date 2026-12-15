import numpy as np
import trimesh

def _nearest_mesh_hits(mesh, origins, directions, max_range):
    """Return nearest hit per ray for one mesh; requires trimesh's rtree backend."""
    intersector = trimesh.ray.ray_triangle.RayMeshIntersector(mesh)
    locations, ray_ids, _ = intersector.intersects_location(
        origins, directions, multiple_hits=True
    )
    if len(locations) == 0:
        return np.full((len(origins), 3), np.nan), np.full(len(origins), np.inf)
    distances = np.linalg.norm(locations - origins[ray_ids], axis=1)
    valid = distances <= max_range
    locations, ray_ids, distances = locations[valid], ray_ids[valid], distances[valid]
    order = np.argsort(distances)
    nearest_points = np.full((len(origins), 3), np.nan)
    nearest_dist = np.full(len(origins), np.inf)
    seen = np.zeros(len(origins), dtype=bool)
    for idx in order:
        rid = ray_ids[idx]
        if not seen[rid]:
            nearest_points[rid] = locations[idx]
            nearest_dist[rid] = distances[idx]
            seen[rid] = True
    return nearest_points, nearest_dist

def simulate_depth_capture(object_mesh, hangar_mesh, origins, directions, spec, rng):
    """
    Truth-side only: raycast object and hangar. Return object hits visible before
    any hangar intersection. The pipeline receives only returned points.
    """
    obj_points, obj_dist = _nearest_mesh_hits(object_mesh, origins, directions, spec.max_range_m)
    _, hangar_dist = _nearest_mesh_hits(hangar_mesh, origins, directions, spec.max_range_m)
    visible = (
        np.isfinite(obj_dist)
        & (obj_dist >= spec.min_range_m)
        & (obj_dist < hangar_dist)
    )
    points = obj_points[visible]
    if len(points):
        # Approximate range noise: perturb each point along its originating ray.
        ray_ids = np.flatnonzero(visible)
        noisy_ranges = obj_dist[visible] + rng.normal(
            0.0, spec.range_noise_sigma_m, size=len(ray_ids)
        )
        points = origins[ray_ids] + directions[ray_ids] * noisy_ranges[:, None]
    return points, int(np.count_nonzero(visible)), int(len(origins))
