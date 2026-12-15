import numpy as np

from simulation.raycasting import _nearest_mesh_hits


def estimate_surface_coverage(
    object_mesh,
    hangar_mesh,
    sample_points,
    sensor_position,
    sensor_rotation,
    spec,
    tolerance_m=0.05,
):
    """
    Estimate surface coverage from a discrete 360-degree LiDAR scan.

    Assumes sensor local +X is forward and local +Z is up.
    Vertical beam angles are uniformly spaced in this initial model.
    """
    samples = np.asarray(sample_points, dtype=float)
    position = np.asarray(sensor_position, dtype=float)
    rotation = np.asarray(sensor_rotation, dtype=float)

    visible = np.zeros(len(samples), dtype=bool)

    sensor_points = (samples - position) @ rotation
    distances = np.linalg.norm(samples - position, axis=1)

    x = sensor_points[:, 0]
    y = sensor_points[:, 1]
    z = sensor_points[:, 2]

    horizontal_distance = np.hypot(x, y)
    azimuth = np.arctan2(y, x)
    elevation = np.arctan2(z, horizontal_distance)

    half_vertical_fov = np.deg2rad(spec.vertical_fov_deg) / 2.0

    in_range_and_fov = (
        (distances >= spec.min_range_m)
        & (distances <= spec.max_range_m)
        & (elevation >= -half_vertical_fov)
        & (elevation <= half_vertical_fov)
        & (horizontal_distance > 1e-8)
    )

    # Find the nearest discrete horizontal beam.
    horizontal_step = 2.0 * np.pi / spec.horizontal_samples
    nearest_azimuth_index = np.rint(
        (azimuth + np.pi) / horizontal_step
    )
    nearest_azimuth = (
            -np.pi + nearest_azimuth_index * horizontal_step
    )
    azimuth_error = np.arctan2(
        np.sin(azimuth - nearest_azimuth),
        np.cos(azimuth - nearest_azimuth),
    )
    azimuth_aligned = (
            np.abs(azimuth_error) <= horizontal_step / 2.0
    )

    # Find the nearest discrete vertical channel.
    if spec.channel_count > 1:
        vertical_step = (
                spec.vertical_fov_deg / (spec.channel_count - 1)
        )
        vertical_step_rad = np.deg2rad(vertical_step)

        nearest_elevation_index = np.rint(
            (elevation + half_vertical_fov) / vertical_step_rad
        )
        nearest_elevation = (
                -half_vertical_fov
                + nearest_elevation_index * vertical_step_rad
        )
        elevation_aligned = (
                np.abs(elevation - nearest_elevation)
                <= vertical_step_rad / 2.0
        )
    else:
        elevation_aligned = (
                np.abs(elevation) <= half_vertical_fov
        )
    candidate_ids = np.flatnonzero(
        in_range_and_fov & azimuth_aligned & elevation_aligned
    )

    if len(candidate_ids) == 0:
        return visible

    candidate_points = samples[candidate_ids]
    directions = candidate_points - position
    target_distances = np.linalg.norm(directions, axis=1)
    directions /= target_distances[:, None]

    origins = np.repeat(position[None, :], len(candidate_ids), axis=0)

    _, object_distances, _ = _nearest_mesh_hits(
        object_mesh, origins, directions, spec.max_range_m
    )
    _, hangar_distances, _ = _nearest_mesh_hits(
        hangar_mesh, origins, directions, spec.max_range_m
    )

    hits_target = (
        np.isfinite(object_distances)
        & (np.abs(object_distances - target_distances) <= tolerance_m)
    )

    not_blocked = (
        ~np.isfinite(hangar_distances)
        | (hangar_distances >= target_distances - tolerance_m)
    )

    visible[candidate_ids] = hits_target & not_blocked
    return visible