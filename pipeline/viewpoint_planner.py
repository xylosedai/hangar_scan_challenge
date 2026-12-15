import numpy as np


def select_next_viewpoint(
    estimated_geometry,
    existing_camera_positions,
    hangar_bounds,
):
    """
    Select a new camera position using only estimated geometry,
    existing camera poses, and hangar dimensions.
    """
    center = np.asarray(estimated_geometry["center"], dtype=float)

    bounds = np.asarray(hangar_bounds, dtype=float)
    lower, upper = bounds

    # Keep candidate cameras safely inside the hangar.
    margin = 5.0
    x_left = lower[0] + margin
    x_right = upper[0] - margin
    y_front = lower[1] + margin
    y_back = upper[1] - margin

    candidates = []

    # Midpoints of the four hangar sides, at three heights.
    for height in (12.0, 17.0, 22.0):
        candidates.extend([
            np.array([x_left, (lower[1] + upper[1]) / 2, height]),
            np.array([x_right, (lower[1] + upper[1]) / 2, height]),
            np.array([(lower[0] + upper[0]) / 2, y_front, height]),
            np.array([(lower[0] + upper[0]) / 2, y_back, height]),
        ])

    existing_directions = []

    for position in existing_camera_positions:
        direction = np.asarray(position, dtype=float) - center
        norm = np.linalg.norm(direction)
        if norm > 1e-6:
            existing_directions.append(direction / norm)

    if not existing_directions:
        raise ValueError("At least one existing camera position is required.")

    best_position = None
    best_score = -np.inf

    for candidate in candidates:
        direction = candidate - center
        norm = np.linalg.norm(direction)

        if norm < 1e-6:
            continue

        direction /= norm

        # Prefer a viewpoint with the greatest angular separation
        # from all existing cameras.
        similarities = [
            np.clip(np.dot(direction, old_direction), -1.0, 1.0)
            for old_direction in existing_directions
        ]

        minimum_angle = min(np.arccos(similarities))

        if minimum_angle > best_score:
            best_score = minimum_angle
            best_position = candidate

    if best_position is None:
        raise RuntimeError("Could not find a valid additional viewpoint.")

    return best_position, float(np.degrees(best_score))
