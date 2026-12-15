import numpy as np


def estimate_object_geometry(points):
    """
    Estimate an object's center and oriented bounding box from measured points.
    Does not access the original object mesh.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    points = points[np.all(np.isfinite(points), axis=1)]

    if len(points) < 20:
        raise ValueError(
            f"Not enough points to estimate object geometry: {len(points)}"
        )

    center = np.median(points, axis=0)
    centered = points - center

    covariance = np.cov(centered, rowvar=False)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)

    order = np.argsort(eigenvalues)[::-1]
    axes = eigenvectors[:, order]

    # Ensure a right-handed coordinate frame.
    if np.linalg.det(axes) < 0:
        axes[:, 2] *= -1

    local_points = centered @ axes

    lower = np.percentile(local_points, 2, axis=0)
    upper = np.percentile(local_points, 98, axis=0)
    dimensions = upper - lower

    # Center of the estimated oriented bounding box.
    estimated_center = center + axes @ ((lower + upper) / 2.0)

    return {
        "center": estimated_center,
        "axes": axes,
        "dimensions": dimensions,
        "point_count": len(points),
    }
