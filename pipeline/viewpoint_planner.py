import numpy as np

from simulation.lidar import look_at_lidar_rotation


def _obb_face_occupancy(points, geometry, bins_per_axis=12):
    """Estimate which measured parts of an observed OBB are already sampled."""
    center = np.asarray(geometry["center"], dtype=float)
    axes = np.asarray(geometry["axes"], dtype=float)
    half = np.maximum(np.asarray(geometry["dimensions"], dtype=float) / 2.0, 1e-6)
    local = (np.asarray(points, dtype=float) - center) @ axes
    normalized = local / half
    dominant_axis = np.argmax(np.abs(normalized), axis=1)
    occupancy = np.zeros(6, dtype=float)

    for axis in range(3):
        for sign_index, sign in enumerate((-1.0, 1.0)):
            face_id = 2 * axis + sign_index
            on_face = (dominant_axis == axis) & (np.sign(normalized[:, axis]) == sign)
            if not np.any(on_face):
                continue

            in_plane_axes = [index for index in range(3) if index != axis]
            coordinates = np.clip(
                (normalized[on_face][:, in_plane_axes] + 1.0) * 0.5,
                0.0,
                np.nextafter(1.0, 0.0),
            )
            cell_ids = np.floor(coordinates * bins_per_axis).astype(int)
            occupied = np.unique(cell_ids[:, 0] * bins_per_axis + cell_ids[:, 1])
            occupancy[face_id] = len(occupied) / float(bins_per_axis**2)

    return occupancy


def select_next_viewpoint(
    estimated_geometry,
    measured_points,
    existing_camera_positions,
    hangar_bounds,
    vertical_fov_deg=45.0,
    max_range_m=90.0,
):
    """Choose a mobile scan pose from measured point-cloud support.

    The score estimates remaining sampling on six faces of the point-cloud OBB.
    It favors candidate poses that can see large, weakly sampled faces, subject
    to the LiDAR's vertical FOV and range. The mesh is never an input.
    """
    center = np.asarray(estimated_geometry["center"], dtype=float)
    axes = np.asarray(estimated_geometry["axes"], dtype=float)
    dimensions = np.maximum(np.asarray(estimated_geometry["dimensions"], dtype=float), 1e-3)
    bounds = np.asarray(hangar_bounds, dtype=float)
    lower, upper = bounds
    margin = 5.0
    heights = (12.0, 17.0, 22.0)
    candidates = []

    for height in heights:
        candidates.extend([
            np.array([lower[0] + margin, (lower[1] + upper[1]) / 2.0, height]),
            np.array([upper[0] - margin, (lower[1] + upper[1]) / 2.0, height]),
            np.array([(lower[0] + upper[0]) / 2.0, lower[1] + margin, height]),
            np.array([(lower[0] + upper[0]) / 2.0, upper[1] - margin, height]),
        ])

    occupancy = _obb_face_occupancy(measured_points, estimated_geometry)
    half = dimensions / 2.0
    face_areas = np.array([
        dimensions[1] * dimensions[2], dimensions[1] * dimensions[2],
        dimensions[0] * dimensions[2], dimensions[0] * dimensions[2],
        dimensions[0] * dimensions[1], dimensions[0] * dimensions[1],
    ])
    face_normals = np.array([
        -axes[:, 0], axes[:, 0], -axes[:, 1], axes[:, 1],
        -axes[:, 2], axes[:, 2],
    ])
    face_centers = np.array([
        center - axes[:, 0] * half[0], center + axes[:, 0] * half[0],
        center - axes[:, 1] * half[1], center + axes[:, 1] * half[1],
        center - axes[:, 2] * half[2], center + axes[:, 2] * half[2],
    ])
    remaining_area = face_areas * (1.0 - occupancy)
    half_fov_sine = np.sin(np.deg2rad(vertical_fov_deg) / 2.0)

    best_position = None
    best_score = -np.inf
    best_details = None

    for candidate in candidates:
        to_center = center - candidate
        distance = np.linalg.norm(to_center)
        if distance <= 1e-6 or distance > max_range_m:
            continue
        rotation = look_at_lidar_rotation(candidate, center)
        view_directions = face_centers - candidate
        face_distances = np.linalg.norm(view_directions, axis=1)
        view_directions /= np.maximum(face_distances[:, None], 1e-9)
        facing = np.maximum(np.sum(face_normals * -view_directions, axis=1), 0.0)
        in_range = face_distances <= max_range_m
        vertical_component = np.abs(view_directions @ rotation[:, 2])
        in_fov = vertical_component <= half_fov_sine
        # Quadratic facing rewards near-frontal observations and suppresses
        # grazing views whose range noise and beam spacing give poor detail.
        score = float(np.sum(remaining_area * facing**2 * in_range * in_fov))

        if score > best_score:
            best_position = candidate
            best_score = score
            best_details = {
                "heuristic_score": score,
                "face_occupancy_fraction": occupancy.tolist(),
                "candidate_distance_m": float(distance),
                "score_note": (
                    "Ordinal OBB face-sampling heuristic; not a prediction "
                    "of scored coverage gain in square meters."
                ),
            }

    if best_position is None:
        raise RuntimeError("No mobile viewpoint is reachable within the sensor range.")

    return best_position, best_details
