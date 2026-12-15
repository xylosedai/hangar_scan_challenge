"""Simulation models for the Hexagon AS1 / AT960 metrology stage.

Operational scan poses are planned from measured point clouds. Mesh raycasts in
this module only synthesize AS1 returns and provide an offline tracker-visibility
audit, matching the simulator's normal truth/measurement boundary.
"""

from dataclasses import dataclass

import numpy as np
import open3d as o3d

from simulation.raycasting import _nearest_mesh_hits


@dataclass(frozen=True)
class AS1Spec:
    # Hexagon AS1 published specifications.
    nominal_standoff_m: float = 0.165
    working_range_half_width_m: float = 0.050
    scan_line_width_m: float = 0.150
    line_rate_hz: float = 300.0
    max_point_rate_hz: float = 1_200_000.0
    max_points_per_line: int = 4000
    minimum_point_spacing_m: float = 0.000027
    sensor_accuracy_mpe_m: float = 0.000016
    tracked_system_accuracy_mpe_m: float = 0.000050

    # Scan-program settings (simulation assumptions, not vendor defaults).
    output_spacing_m: float = 0.003
    scan_speed_mps: float = 0.30
    maximum_incidence_deg: float = 60.0
    maximum_range_dropout_probability: float = 0.0
    point_repeatability_mpe_m: float = 0.000013


@dataclass(frozen=True)
class TrackerSpec:
    # AT960 + AP21 + AS1 paired-system figures from Hexagon.
    horizontal_fov_deg: float = 360.0
    vertical_fov_deg: float = 290.0
    as1_full_accuracy_range_m: float = 30.0
    tracker_measurement_rate_hz: float = 1000.0
    paired_system_accuracy_mpe_m: float = 0.000050
    angular_performance_base_mpe_m: float = 0.000015
    angular_performance_slope_mpe_m_per_m: float = 0.000006
    distance_mpe_m: float = 0.000010

    # Uncertainty budget items below are explicit simulation assumptions.
    station_control_mpe_m: float = 0.0005
    station_control_angle_mpe_deg: float = 0.005
    scanner_tracker_extrinsic_mpe_m: float = 0.0002
    scanner_tracker_extrinsic_angle_mpe_deg: float = 0.02
    unreported_pose_angle_mpe_deg: float = 0.02


def bounded_vector(rng, radius):
    """Sample a direction uniformly and a magnitude uniformly inside a ball."""
    direction = rng.normal(size=3)
    norm = np.linalg.norm(direction)
    if norm < 1e-12:
        direction = np.array([1.0, 0.0, 0.0])
        norm = 1.0
    return direction / norm * float(radius) * rng.random() ** (1.0 / 3.0)


def small_rotation(rng, max_angle_deg):
    """Return a bounded random rotation matrix (angle is not a Gaussian sigma)."""
    axis = rng.normal(size=3)
    axis /= max(np.linalg.norm(axis), 1e-12)
    angle = np.deg2rad(float(max_angle_deg)) * rng.random()
    x, y, z = axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + np.sin(angle) * cross + (1.0 - np.cos(angle)) * (cross @ cross)


def fit_rigid_transform(source, target):
    """Least-squares rigid transform mapping row-vector source to target."""
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)
    if source.shape != target.shape or source.ndim != 2 or source.shape[1] != 3:
        raise ValueError("source and target must be matching N x 3 arrays")
    if len(source) < 3:
        raise ValueError("at least three control points are required")
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, _, vt = np.linalg.svd(covariance)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0:
        u[:, -1] *= -1
        rotation = u @ vt
    translation = target_center - source_center @ rotation
    return rotation, translation


def calibrate_tracker_stations(stations, hangar_bounds, spec, rng, control_count=12):
    """Register tracker frames to surveyed hangar control points.

    Control monuments are modeled as surveyed hangar infrastructure. Their
    positions and the station-control residual are assumptions in config; no
    object geometry is used here.
    """
    lower, upper = np.asarray(hangar_bounds, dtype=float)
    x_values = np.linspace(lower[0] + 2.0, upper[0] - 2.0, 4)
    y_values = np.linspace(lower[1] + 2.0, upper[1] - 2.0, 3)
    z_values = [max(1.0, lower[2] + 1.5), min(upper[2] - 1.5, 20.0)]
    candidates = np.array(
        [[x, y, z] for z in z_values for x in x_values for y in y_values],
        dtype=float,
    )
    if control_count < 3:
        raise ValueError("control_count must be at least three")
    ids = np.linspace(0, len(candidates) - 1, control_count).round().astype(int)
    controls_world = candidates[ids]

    calibrated = []
    station_errors = []
    for station in stations:
        position = np.asarray(station["position_m"], dtype=float)
        # The tracked station frame is assumed level and aligned with hangar axes.
        observed_local = controls_world - position
        observed_local += np.array([
            bounded_vector(rng, spec.station_control_mpe_m)
            for _ in range(control_count)
        ])
        rotation, translation = fit_rigid_transform(observed_local, controls_world)
        translation += bounded_vector(rng, spec.station_control_mpe_m)
        rotation = rotation @ small_rotation(
            rng, spec.station_control_angle_mpe_deg
        )
        station_record = dict(station)
        station_record["world_from_station_rotation"] = rotation
        station_record["world_from_station_translation_m"] = translation
        calibrated.append(station_record)
        station_errors.append({
            "station_id": station["station_id"],
            "control_point_count": control_count,
            "translation_error_m_offline": float(np.linalg.norm(translation - position)),
            "control_registration_rms_m_offline": float(np.sqrt(np.mean(np.sum(
                (observed_local @ rotation + translation - controls_world) ** 2,
                axis=1,
            )))),
        })
    return calibrated, station_errors, controls_world


def tracker_fov_and_range_visible(station, target, spec):
    """Range/FOV visibility without object geometry (operational planner use)."""
    delta = np.asarray(target, dtype=float) - np.asarray(station["position_m"], dtype=float)
    distance = float(np.linalg.norm(delta))
    if distance <= 1e-8 or distance > spec.as1_full_accuracy_range_m:
        return False, distance
    elevation = np.degrees(np.arcsin(np.clip(delta[2] / distance, -1.0, 1.0)))
    return abs(elevation) <= spec.vertical_fov_deg / 2.0, distance


def audit_tracker_line_of_sight(stations, targets, hangar_mesh, object_mesh, spec):
    """Truth-side visibility audit; never called by the operational planner."""
    targets = np.asarray(targets, dtype=float).reshape(-1, 3)
    visibility = np.zeros((len(targets), len(stations)), dtype=bool)
    distances = np.full((len(targets), len(stations)), np.inf, dtype=float)
    for target_id, target in enumerate(targets):
        for station_id, station in enumerate(stations):
            in_fov, distance = tracker_fov_and_range_visible(station, target, spec)
            distances[target_id, station_id] = distance
            if not in_fov:
                continue
            direction = target - np.asarray(station["position_m"], dtype=float)
            direction /= np.linalg.norm(direction)
            origin = np.asarray(station["position_m"], dtype=float)[None, :]
            ray = direction[None, :]
            _, object_distances, _ = _nearest_mesh_hits(
                object_mesh, origin, ray, spec.as1_full_accuracy_range_m
            )
            _, hangar_distances, _ = _nearest_mesh_hits(
                hangar_mesh, origin, ray, spec.as1_full_accuracy_range_m
            )
            object_clear = (
                not np.isfinite(object_distances[0])
                or object_distances[0] >= distance - 0.002
            )
            hangar_clear = (
                not np.isfinite(hangar_distances[0])
                or hangar_distances[0] >= distance - 0.002
            )
            visibility[target_id, station_id] = object_clear and hangar_clear
    return visibility, distances


def observed_cloud_line_of_sight(station, target, observed_points, hangar_mesh, spec):
    """Operational approximation using measured-point occupancy and hangar map."""
    in_fov, distance = tracker_fov_and_range_visible(station, target, spec)
    if not in_fov:
        return False, distance
    origin = np.asarray(station["position_m"], dtype=float)
    direction = np.asarray(target, dtype=float) - origin
    direction /= distance
    _, hangar_distance, _ = _nearest_mesh_hits(
        hangar_mesh,
        origin[None, :],
        direction[None, :],
        spec.as1_full_accuracy_range_m,
    )
    if np.isfinite(hangar_distance[0]) and hangar_distance[0] < distance - 0.002:
        return False, distance

    points = np.asarray(observed_points, dtype=float).reshape(-1, 3)
    if len(points):
        relative = points - origin
        along = relative @ direction
        valid = (along > 0.25) & (along < distance - 0.10)
        if np.any(valid):
            closest = origin + along[valid, None] * direction
            lateral = np.linalg.norm(points[valid] - closest, axis=1)
            if np.any(lateral < 0.12):
                return False, distance
    return True, distance


def plan_as1_patches_from_cloud(points, estimated_center, spacing_m=0.45, max_patches=48):
    """Create candidate scan patches from observed returns only.

    The point cloud is voxel reduced and local PCA supplies a surface normal.
    The center/normal orientation is only a coarse heuristic; rejected or
    occluded patches are expected and do not consult the object STL.
    """
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(np.asarray(points, dtype=float))
    reduced = cloud.voxel_down_sample(voxel_size=float(spacing_m))
    if len(reduced.points) < 6:
        return []
    reduced.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=spacing_m * 2.5, max_nn=24)
    )
    centers = np.asarray(reduced.points)
    normals = np.asarray(reduced.normals)
    center = np.asarray(estimated_center, dtype=float)
    patches = []
    for point, normal in zip(centers, normals):
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            continue
        normal = normal / norm
        if np.dot(normal, point - center) < 0:
            normal = -normal
        # A stable tangent basis, with near-parallel fallback.
        axis = np.array([0.0, 0.0, 1.0])
        if abs(np.dot(axis, normal)) > 0.9:
            axis = np.array([0.0, 1.0, 0.0])
        tangent = np.cross(axis, normal)
        tangent /= max(np.linalg.norm(tangent), 1e-12)
        patches.append({"center": point.copy(), "normal": normal, "tangent": tangent})
    if not patches:
        return []
    # Greedy farthest-point sampling spreads candidates through the observed
    # cloud instead of relying on implementation-dependent voxel ordering.
    limit = min(len(patches), int(max_patches))
    if limit <= 0:
        return []
    selected = [int(np.argmin(np.linalg.norm(centers - center, axis=1)))]
    nearest = np.linalg.norm(centers - centers[selected[0]], axis=1)
    while len(selected) < limit:
        next_id = int(np.argmax(nearest))
        selected.append(next_id)
        nearest = np.minimum(nearest, np.linalg.norm(centers - centers[next_id], axis=1))
    return [patches[i] for i in selected]


def estimate_tracker_pose(
    station,
    true_position,
    true_rotation,
    spec,
    rng,
    measurement_mpe_m=None,
):
    """Estimate scanner pose with separate bounded measurement/calibration terms."""
    true_position = np.asarray(true_position, dtype=float)
    true_rotation = np.asarray(true_rotation, dtype=float)
    world_from_station_rotation = np.asarray(
        station["world_from_station_rotation"], dtype=float
    )
    world_from_station_translation = np.asarray(
        station["world_from_station_translation_m"], dtype=float
    )

    # A scanner-mounted AP21 target is 100 mm from the optical origin. This
    # lever arm is a simulation geometry assumption, not a Hexagon dimension.
    target_offset_scanner = np.array([0.0, 0.0, -0.100])
    target_true_world = true_position + true_rotation @ target_offset_scanner
    target_true_station = (
        target_true_world - np.asarray(station["position_m"], dtype=float)
    ) @ world_from_station_rotation.T

    tracker_mpe = (
        spec.paired_system_accuracy_mpe_m
        if measurement_mpe_m is None
        else float(measurement_mpe_m)
    )
    measured_target_station = target_true_station + bounded_vector(rng, tracker_mpe)
    pose_rotation_error = small_rotation(rng, spec.unreported_pose_angle_mpe_deg)
    scanner_rotation_station = (
        true_rotation @ world_from_station_rotation.T
    ) @ pose_rotation_error
    extrinsic_rotation_error = small_rotation(
        rng, spec.scanner_tracker_extrinsic_angle_mpe_deg
    )
    scanner_rotation_station = scanner_rotation_station @ extrinsic_rotation_error

    target_offset_error = bounded_vector(
        rng, spec.scanner_tracker_extrinsic_mpe_m
    )
    scanner_offset_station = target_offset_scanner + target_offset_error
    scanner_origin_station = (
        measured_target_station - scanner_rotation_station @ scanner_offset_station
    )
    estimated_position = (
        scanner_origin_station @ world_from_station_rotation.T
        + world_from_station_translation
    )
    estimated_rotation = scanner_rotation_station @ world_from_station_rotation.T
    return estimated_position, estimated_rotation, {
        "tracker_measurement_mpe_m": tracker_mpe,
        "tracker_measurement_error_m": float(np.linalg.norm(
            measured_target_station - target_true_station
        )),
        "scanner_tracker_extrinsic_error_m": float(np.linalg.norm(target_offset_error)),
        "station_frame_translation_error_m": float(np.linalg.norm(
            world_from_station_translation - np.asarray(station["position_m"])
        )),
    }


def scanline_patch_rays(center, normal, tangent, spec):
    """Make a configurable AS1 line scan over one 150 mm square surface patch."""
    center = np.asarray(center, dtype=float)
    normal = np.asarray(normal, dtype=float)
    normal /= max(np.linalg.norm(normal), 1e-12)
    tangent = np.asarray(tangent, dtype=float)
    tangent -= np.dot(tangent, normal) * normal
    tangent /= max(np.linalg.norm(tangent), 1e-12)
    sweep = np.cross(-normal, tangent)
    sweep /= max(np.linalg.norm(sweep), 1e-12)

    line_width = spec.scan_line_width_m
    spacing = max(spec.output_spacing_m, spec.minimum_point_spacing_m)
    points_per_line = min(
        spec.max_points_per_line,
        int(np.floor(line_width / spacing)) + 1,
    )
    line_offsets = np.linspace(-line_width / 2.0, line_width / 2.0, points_per_line)
    line_step_m = max(spec.scan_speed_mps / spec.line_rate_hz, spacing)
    line_count = int(np.floor(line_width / line_step_m)) + 1
    sweep_offsets = np.linspace(-line_width / 2.0, line_width / 2.0, line_count)

    all_origins = []
    all_directions = []
    all_line_ids = []
    line_positions = []
    rotation = np.column_stack((tangent, sweep, -normal))
    for line_id, sweep_offset in enumerate(sweep_offsets):
        origin = center + sweep * sweep_offset + normal * spec.nominal_standoff_m
        targets = (
            center[None, :]
            + sweep[None, :] * sweep_offset
            + tangent[None, :] * line_offsets[:, None]
        )
        directions = targets - origin[None, :]
        directions /= np.maximum(np.linalg.norm(directions, axis=1)[:, None], 1e-12)
        all_origins.append(np.repeat(origin[None, :], points_per_line, axis=0))
        all_directions.append(directions)
        all_line_ids.append(np.full(points_per_line, line_id, dtype=int))
        line_positions.append(origin)
    origins = np.vstack(all_origins)
    directions = np.vstack(all_directions)
    line_ids = np.concatenate(all_line_ids)
    line_positions = np.asarray(line_positions)

    # Enforce the published 1.2 Mpoint/s ceiling if config requests denser sampling.
    acquisition_s = line_count / spec.line_rate_hz
    if len(origins) / max(acquisition_s, 1e-12) > spec.max_point_rate_hz:
        max_total = int(spec.max_point_rate_hz * acquisition_s)
        keep = np.linspace(0, len(origins) - 1, max_total).astype(int)
        origins, directions, line_ids = origins[keep], directions[keep], line_ids[keep]
    return origins, directions, line_ids, line_positions, rotation, acquisition_s


def simulate_as1_patch(
    object_mesh,
    hangar_mesh,
    center,
    normal,
    tangent,
    station,
    as1_spec,
    tracker_spec,
    rng,
):
    """Synthesize one close-range AS1 scan patch and transform via AT960 estimates."""
    origins, directions, line_ids, line_positions, local_rotation, acquisition_s = (
        scanline_patch_rays(center, normal, tangent, as1_spec)
    )
    hit_points, hit_distances, hit_faces = _nearest_mesh_hits(
        object_mesh, origins, directions,
        as1_spec.nominal_standoff_m + as1_spec.working_range_half_width_m,
    )
    _, hangar_distances, _ = _nearest_mesh_hits(
        hangar_mesh, origins, directions,
        as1_spec.nominal_standoff_m + as1_spec.working_range_half_width_m,
    )

    min_range = as1_spec.nominal_standoff_m - as1_spec.working_range_half_width_m
    max_range = as1_spec.nominal_standoff_m + as1_spec.working_range_half_width_m
    valid = (
        np.isfinite(hit_distances)
        & (hit_distances >= min_range)
        & (hit_distances <= max_range)
        & (hit_distances < hangar_distances)
    )

    # A 60-degree incidence cutoff and range-independent dropout are configurable
    # assumptions; the cited AS1 pages do not publish a single incidence curve.
    valid_ids = np.flatnonzero(valid)
    if len(valid_ids):
        normals = np.asarray(object_mesh.face_normals, dtype=float)[hit_faces[valid_ids]]
        incidence_cos = np.abs(np.sum(normals * directions[valid_ids], axis=1))
        incidence_limit = np.cos(np.deg2rad(as1_spec.maximum_incidence_deg))
        incidence_valid = incidence_cos >= incidence_limit
        if as1_spec.maximum_range_dropout_probability > 0:
            incidence_valid &= rng.random(len(valid_ids)) >= as1_spec.maximum_range_dropout_probability
        valid[valid_ids] = incidence_valid

    valid_ids = np.flatnonzero(valid)
    if len(valid_ids) == 0:
        return np.empty((0, 3)), {
            "rays": int(len(origins)), "returns": 0,
            "acquisition_time_s": acquisition_s,
            "point_spacing_setting_m": float(as1_spec.output_spacing_m),
            "uncertainty_components": {},
        }

    # The published AS1 value is a feature accuracy metric, not a per-point
    # standard deviation. Treat it as a patch-shared bounded form bias, then
    # add a separate explicit bounded point-repeatability assumption.
    feature_bias = rng.uniform(
        -as1_spec.sensor_accuracy_mpe_m,
        as1_spec.sensor_accuracy_mpe_m,
    )
    point_residual = rng.uniform(
        -as1_spec.point_repeatability_mpe_m,
        as1_spec.point_repeatability_mpe_m,
        size=len(valid_ids),
    )
    sensor_error = feature_bias + point_residual
    measured_world = origins[valid_ids] + directions[valid_ids] * (
        hit_distances[valid_ids] + sensor_error
    )[:, None]
    line_ids_valid = line_ids[valid_ids]
    sensor_local = (
        measured_world - line_positions[line_ids_valid]
    ) @ local_rotation

    estimated_world = np.empty_like(measured_world, dtype=float)
    uncertainty = []
    for line_id in np.unique(line_ids_valid):
        mask = line_ids_valid == line_id
        true_position = line_positions[line_id]
        target_range = float(np.linalg.norm(
            line_positions[line_id] - np.asarray(station["position_m"])
        ))
        angular_mpe = (
            tracker_spec.angular_performance_base_mpe_m
            + tracker_spec.angular_performance_slope_mpe_m_per_m * target_range
        )
        measurement_mpe = float(np.sqrt(2.0 * angular_mpe ** 2 + tracker_spec.distance_mpe_m ** 2))
        estimated_position, estimated_rotation, error_components = estimate_tracker_pose(
            station,
            true_position,
            local_rotation,
            tracker_spec,
            rng,
            measurement_mpe_m=measurement_mpe,
        )
        estimated_world[mask] = (
            sensor_local[mask] @ estimated_rotation.T + estimated_position
        )
        uncertainty.append(error_components)

    component_names = (
        "tracker_measurement_error_m",
        "scanner_tracker_extrinsic_error_m",
        "station_frame_translation_error_m",
    )
    uncertainty_summary = {
        name: float(np.max([item[name] for item in uncertainty]))
        for name in component_names
    }
    uncertainty_summary["as1_sensor_error_mpe_m"] = as1_spec.sensor_accuracy_mpe_m
    uncertainty_summary["as1_point_repeatability_mpe_assumption_m"] = as1_spec.point_repeatability_mpe_m
    uncertainty_summary["unreported_pose_angle_mpe_deg_assumption"] = (
        tracker_spec.unreported_pose_angle_mpe_deg
    )
    return estimated_world, {
        "rays": int(len(origins)),
        "returns": int(len(estimated_world)),
        "acquisition_time_s": acquisition_s,
        "line_count": int(len(line_positions)),
        "points_per_line": int(len(origins) / max(len(line_positions), 1)),
        "point_spacing_setting_m": float(as1_spec.output_spacing_m),
        "uncertainty_components": uncertainty_summary,
    }
