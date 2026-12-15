
import numpy as np

from simulation.raycasting import _nearest_mesh_hits


def estimate_surface_coverage(
    object_mesh,
    hangar_mesh,
    sample_points,
    camera_position,
    camera_rotation,
    spec,
    tolerance_m=0.05,
):
    """
    Determine which sampled object surface points are visible from a camera.

    A sample is visible when:
    - It is inside the camera's field of view.
    - It is within the camera's range.
    - The first object intersection is approximately at the sample point.
    - The hangar does not occlude it.
    """

    samples = np.asarray(sample_points, dtype=float)
    position = np.asarray(camera_position, dtype=float)
    rotation = np.asarray(camera_rotation, dtype=float)

    visible = np.zeros(len(samples), dtype=bool)

    # Transform sample positions into camera coordinates.
    camera_points = (samples - position) @ rotation
    distances = np.linalg.norm(samples - position, axis=1)

    # Camera local +Z points forward.
    z = camera_points[:, 2]

    horizontal_limit = np.tan(
        np.deg2rad(spec.horizontal_fov_deg) / 2.0
    )
    vertical_limit = np.tan(
        np.deg2rad(spec.vertical_fov_deg) / 2.0
    )

    in_fov = (
        (z > 0)
        & (np.abs(camera_points[:, 0]) <= z * horizontal_limit)
        & (np.abs(camera_points[:, 1]) <= z * vertical_limit)
        & (distances >= spec.min_range_m)
        & (distances <= spec.max_range_m)
    )

    candidate_ids = np.flatnonzero(in_fov)

    if len(candidate_ids) == 0:
        return visible

    candidate_points = samples[candidate_ids]

    directions = candidate_points - position
    directions /= np.linalg.norm(directions, axis=1)[:, None]

    origins = np.repeat(
        position[None, :], len(candidate_ids), axis=0
    )

    # Find the first intersection with the object and hangar.
    _, object_distances, _ = _nearest_mesh_hits(
        object_mesh, origins, directions, spec.max_range_m
    )

    _, hangar_distances, _ = _nearest_mesh_hits(
        hangar_mesh, origins, directions, spec.max_range_m
    )

    target_distances = distances[candidate_ids]

    # The first object intersection must be at the sampled surface point.
    hits_target = (
        np.isfinite(object_distances)
        & (np.abs(object_distances - target_distances) <= tolerance_m)
    )

    # Reject samples blocked by the hangar.
    not_blocked = (
        ~np.isfinite(hangar_distances)
        | (hangar_distances >= target_distances - tolerance_m)
    )

    visible[candidate_ids] = hits_target & not_blocked

    return visible
