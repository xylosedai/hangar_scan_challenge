"""Station pose from surveyed targets (no simulator ground truth)."""

import numpy as np


def solve_pose(local, world, weight=None):
    """Weighted least-squares rigid transform (Kabsch), sensor to hangar frame."""
    weight = np.ones(len(local)) if weight is None else weight
    weight = weight / weight.sum()
    local_mean, world_mean = weight @ local, weight @ world
    u, _, vt = np.linalg.svd((local - local_mean).T @ ((world - world_mean) * weight[:, None]))
    d = np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))])
    rotation = vt.T @ d @ u.T
    return world_mean - rotation @ local_mean, rotation


def resect(ids, measured, surveyed, reject_sigma=4.0):
    """Return (position, rotation, rms, n_used) or None if the geometry is too weak."""
    if len(ids) < 4:
        return None
    # Expected error of each target grows with range (angular accuracy of the scanner).
    sigma = np.hypot(0.0009, 9.2e-5 * np.linalg.norm(measured, axis=1))
    weight = 1 / sigma ** 2
    keep = np.ones(len(ids), bool)
    for _ in range(3):
        position, rotation = solve_pose(measured[keep], surveyed[ids[keep]], weight[keep])
        residual = np.linalg.norm(measured @ rotation.T + position - surveyed[ids], axis=1)
        new_keep = residual < reject_sigma * np.sqrt(3) * sigma
        if new_keep.sum() < 4 or np.array_equal(new_keep, keep):
            break
        keep = new_keep
    spread = np.linalg.svd(measured[keep] - measured[keep].mean(0), compute_uv=False)
    if spread[1] < 2.0:          # targets nearly in a line
        return None
    rms = float(np.sqrt(np.mean(residual[keep] ** 2)))
    return position, rotation, rms, int(keep.sum())
