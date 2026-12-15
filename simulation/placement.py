
import numpy as np

from simulation.camera import look_at_rotation
from simulation.coverage import estimate_surface_coverage


def select_camera_positions(
    object_mesh,
    hangar_mesh,
    coverage_samples,
    spec,
    camera_count=4,
):
    """
    Greedy offline camera-placement optimizer.

    IMPORTANT: This uses the object mesh to score candidate positions.
    It is for simulation benchmarking only, not challenge test-time use.
    """

    bounds = hangar_mesh.bounds
    center = bounds.mean(axis=0)
    half_extents = (bounds[1] - bounds[0]) / 2.0

    target = np.array([
        center[0],
        center[1],
        8.0,
    ])

    # Generate candidate positions around the hangar perimeter.
    candidates = []

    for height in [12.0, 17.0, 22.0]:
        for angle in np.linspace(0, 2 * np.pi, 24, endpoint=False):
            x = center[0] + 0.88 * half_extents[0] * np.cos(angle)
            y = center[1] + 0.88 * half_extents[1] * np.sin(angle)

            candidates.append(np.array([x, y, height]))

    # Evaluate visibility from every candidate.
    candidate_masks = []

    for position in candidates:
        rotation = look_at_rotation(position, target)

        visible = estimate_surface_coverage(
            object_mesh,
            hangar_mesh,
            coverage_samples,
            position,
            rotation,
            spec,
        )

        candidate_masks.append(visible)

    # Greedily select cameras that add the most new coverage.
    selected_positions = []
    selected_indices = []
    covered = np.zeros(len(coverage_samples), dtype=bool)

    remaining = set(range(len(candidates)))

    for _ in range(min(camera_count, len(candidates))):
        best_index = None
        best_gain = -1

        for index in remaining:
            new_points = candidate_masks[index] & ~covered
            gain = int(np.count_nonzero(new_points))

            if gain > best_gain:
                best_gain = gain
                best_index = index

        if best_index is None or best_gain <= 0:
            break

        selected_indices.append(best_index)
        selected_positions.append(candidates[best_index])
        covered |= candidate_masks[best_index]
        remaining.remove(best_index)

    return selected_positions, covered, selected_indices
