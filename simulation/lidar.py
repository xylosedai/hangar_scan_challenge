from dataclasses import dataclass
import numpy as np


@dataclass
class LidarSpec:
    # Ouster OS1-128 Rev8, initial simulation configuration.
    vertical_fov_deg: float = 45.0
    channel_count: int = 128
    horizontal_samples: int = 2048
    rotation_rate_hz: float = 10.0

    min_range_m: float = 0.5
    max_range_m: float = 90.0

    # Provisional noise and localization assumptions.
    # Replace with a validated sensor/error model later.
    range_noise_sigma_m: float = 0.010
    pose_position_sigma_m: float = 0.005
    pose_angle_sigma_deg: float = 0.10

    # Optional manufacturer-published, range-banded precision model. When
    # unset, the original scalar-noise LiDAR baseline is unchanged.
    range_noise_distance_edges_m: tuple | None = None
    range_noise_sigma_by_band_m: tuple | None = None
    max_range_detection_probability: float = 1.0
    detection_probability_falloff_exponent: float = 2.0


def range_noise_sigma(distance_m, spec: LidarSpec):
    """Return the configured range standard deviation for each distance."""
    distances = np.asarray(distance_m, dtype=float)
    if spec.range_noise_distance_edges_m is None:
        return np.full(distances.shape, spec.range_noise_sigma_m, dtype=float)
    edges = np.asarray(spec.range_noise_distance_edges_m, dtype=float)
    sigmas = np.asarray(spec.range_noise_sigma_by_band_m, dtype=float)
    if len(sigmas) != len(edges) + 1:
        raise ValueError("range noise requires one more sigma band than distance edge")
    return sigmas[np.digitize(distances, edges)]


def look_at_lidar_rotation(position, target):
    """Return sensor-to-world rotation: local +X forward, +Z approximately up."""
    position = np.asarray(position, dtype=float)
    target = np.asarray(target, dtype=float)

    forward = target - position
    forward /= np.linalg.norm(forward)

    world_up = np.array([0.0, 0.0, 1.0])
    left = np.cross(world_up, forward)

    if np.linalg.norm(left) < 1e-8:
        world_up = np.array([0.0, 1.0, 0.0])
        left = np.cross(world_up, forward)

    left /= np.linalg.norm(left)
    up = np.cross(forward, left)
    up /= np.linalg.norm(up)

    return np.column_stack((forward, left, up))


def lidar_rays(position, rotation, spec: LidarSpec):
    """Generate one full OS1-style scan using uniformly spaced beam angles."""
    azimuths = np.linspace(
        -np.pi, np.pi, spec.horizontal_samples, endpoint=False
    )

    half_fov = np.deg2rad(spec.vertical_fov_deg) / 2.0
    elevations = np.linspace(
        -half_fov, half_fov, spec.channel_count
    )

    az, el = np.meshgrid(azimuths, elevations)

    cos_el = np.cos(el)
    local_directions = np.stack(
        (
            cos_el * np.cos(az),
            cos_el * np.sin(az),
            np.sin(el),
        ),
        axis=-1,
    ).reshape(-1, 3)

    world_directions = local_directions @ np.asarray(rotation).T
    origins = np.repeat(
        np.asarray(position, dtype=float)[None, :],
        len(world_directions),
        axis=0,
    )

    return origins, world_directions
