"""Simulator-only object placement helpers.

Object geometry is used here only to create a physically feasible test scene.
The scan planner and reconstruction pipeline must never import this module.
"""

import numpy as np
import trimesh


def stage_object_on_hangar_floor(
    object_mesh,
    hangar_mesh,
    rng,
    horizontal_margin_m=1.0,
    max_orientation_attempts=10000,
):
    """Randomize yaw and XY position while keeping the object inside the floor.

    A uniformly sampled yaw is accepted only when the object's XY bounding box
    fits the hangar's conservative interior bounds. The remaining feasible XY
    area is then sampled uniformly. The object's lowest vertex is placed at
    z=0, matching the supplied challenge assets' floor convention.

    Returns the staged mesh and simulator-only placement metadata.
    """
    staged = object_mesh.copy()
    original_bounds = np.asarray(staged.bounds, dtype=float)
    center_xy = staged.bounding_box.centroid[:2].copy()
    staged.apply_translation([-center_xy[0], -center_xy[1], 0.0])
    staged.apply_translation([0.0, 0.0, -float(staged.bounds[0, 2])])

    hangar_bounds = np.asarray(hangar_mesh.bounds, dtype=float)
    lower = hangar_bounds[0, :2] + horizontal_margin_m
    upper = hangar_bounds[1, :2] - horizontal_margin_m
    floor_z = 0.0
    ceiling_z = hangar_bounds[1, 2] - horizontal_margin_m
    if staged.bounds[1, 2] > ceiling_z:
        raise ValueError(
            "Object is taller than the conservative hangar work volume: "
            f"{staged.bounds[1, 2]:.3f} m > {ceiling_z:.3f} m"
        )

    # Sampling angles and rejecting infeasible bounding boxes gives a uniform
    # distribution over feasible yaw values, including the 90-degree cases.
    accepted = None
    for _ in range(max_orientation_attempts):
        heading = float(rng.uniform(0.0, 2.0 * np.pi))
        rotation = trimesh.transformations.rotation_matrix(
            heading, [0.0, 0.0, 1.0]
        )
        candidate = staged.copy()
        candidate.apply_transform(rotation)
        candidate_bounds = np.asarray(candidate.bounds, dtype=float)
        extents = candidate_bounds[1, :2] - candidate_bounds[0, :2]
        available = upper - lower
        if np.all(extents <= available):
            accepted = (candidate, heading, candidate_bounds, extents)
            break

    if accepted is None:
        raise ValueError(
            "Could not find a feasible object orientation inside the hangar "
            "floor bounds."
        )

    staged, heading, staged_bounds, extents = accepted
    center_low = lower + extents / 2.0
    center_high = upper - extents / 2.0
    center = rng.uniform(center_low, center_high)
    translation = np.array([
        center[0] - (staged_bounds[0, 0] + staged_bounds[1, 0]) / 2.0,
        center[1] - (staged_bounds[0, 1] + staged_bounds[1, 1]) / 2.0,
        floor_z - staged.bounds[0, 2],
    ])
    staged.apply_translation(translation)

    return staged, {
        "heading_rad": heading,
        "translation_m": translation,
        "floor_margin_m": float(horizontal_margin_m),
        "original_bounds_m": original_bounds,
    }
