import numpy as np
import open3d as o3d


def _make_cloud(points):
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(
        np.asarray(points, dtype=float)
    )
    return cloud


def _rotation_angle_degrees(rotation):
    value = (np.trace(rotation) - 1.0) / 2.0
    value = np.clip(value, -1.0, 1.0)
    return float(np.degrees(np.arccos(value)))


def register_scans(
    scans,
    voxel_size=0.25,
    max_correspondence_distance=0.5,
    min_fitness=0.30,
    max_translation_correction=1.0,
    max_rotation_correction_deg=5.0,
):
    """
    Refine estimated world-frame scan alignment using sequential ICP.

    The first scan is the fixed reference. Each later scan is aligned
    against the accumulated registered cloud, starting from its
    estimated world-frame pose.

    No ground-truth object geometry is used.
    """
    if not scans:
        raise ValueError("No scans supplied for registration.")

    registered = []
    reports = []

    for index, points in enumerate(scans):
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.all(np.isfinite(points), axis=1)]

        if len(points) < 30:
            registered.append(points.copy())
            reports.append({
                "scan_id": index,
                "accepted": False,
                "reason": "Too few points for registration.",
                "point_count": len(points),
            })
            continue

        # The first scan establishes the reference frame.
        if not registered:
            registered.append(points.copy())
            reports.append({
                "scan_id": index,
                "accepted": True,
                "method": "reference_scan",
                "point_count": len(points),
            })
            continue

        source = _make_cloud(points)
        target_points = np.vstack(registered)
        target = _make_cloud(target_points)

        source_down = source.voxel_down_sample(voxel_size)
        target_down = target.voxel_down_sample(voxel_size)

        if len(source_down.points) < 30 or len(target_down.points) < 30:
            registered.append(points.copy())
            reports.append({
                "scan_id": index,
                "accepted": False,
                "reason": "Insufficient downsampled points.",
                "point_count": len(points),
            })
            continue

        result = o3d.pipelines.registration.registration_icp(
            source_down,
            target_down,
            max_correspondence_distance,
            np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPoint(),
            o3d.pipelines.registration.ICPConvergenceCriteria(
                max_iteration=60
            ),
        )

        transform = result.transformation
        translation = float(np.linalg.norm(transform[:3, 3]))
        rotation_deg = _rotation_angle_degrees(transform[:3, :3])

        accepted = (
            np.isfinite(result.fitness)
            and np.isfinite(result.inlier_rmse)
            and result.fitness >= min_fitness
            and translation <= max_translation_correction
            and rotation_deg <= max_rotation_correction_deg
        )

        if accepted:
            aligned = np.asarray(source.transform(transform).points).copy()
        else:
            # Retain the original estimated world-frame placement.
            aligned = points.copy()

        registered.append(aligned)

        reports.append({
            "scan_id": index,
            "accepted": bool(accepted),
            "fitness": float(result.fitness),
            "inlier_rmse_m": float(result.inlier_rmse),
            "translation_correction_m": translation,
            "rotation_correction_deg": rotation_deg,
            "point_count": len(points),
            "reason": (
                "ICP correction accepted"
                if accepted
                else "ICP correction rejected; retained estimated pose"
            ),
        })

    return registered, reports