"""Offline approximation of the challenge's point-cloud scoring metrics.

This module is evaluation-only: it requires the ground-truth object mesh and
must not be used by the deployed scan pipeline or viewpoint planner.
"""

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
import trimesh


def _raycasting_scene(mesh):
    vertices = o3d.core.Tensor(
        np.asarray(mesh.vertices, dtype=np.float32),
        dtype=o3d.core.Dtype.Float32,
    )
    triangles = o3d.core.Tensor(
        np.asarray(mesh.faces, dtype=np.int32),
        dtype=o3d.core.Dtype.Int32,
    )
    triangle_mesh = o3d.t.geometry.TriangleMesh(vertices, triangles)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(triangle_mesh)
    return scene


def point_to_surface_distances(mesh, points, chunk_size=100000):
    """Return each point's Euclidean distance to the closest mesh surface."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if len(points) == 0:
        return np.empty(0, dtype=float)

    scene = _raycasting_scene(mesh)
    distances = np.empty(len(points), dtype=np.float32)
    for start in range(0, len(points), chunk_size):
        stop = min(start + chunk_size, len(points))
        query = o3d.core.Tensor(points[start:stop], dtype=o3d.core.Dtype.Float32)
        closest = scene.compute_closest_points(query)["points"].numpy()
        distances[start:stop] = np.linalg.norm(points[start:stop] - closest, axis=1)
    return distances.astype(float)


def evaluate_point_cloud(
    ground_truth_mesh,
    scan_points,
    sample_count=200000,
    seed=7,
    coverage_tolerance_m=0.003,
    max_scored_error_m=0.100,
):
    """Measure scan-to-surface error and sampled surface coverage.

    Points more than 100 mm from the ground-truth surface are excluded from
    RMS, matching the challenge description. Coverage is estimated by uniform
    area sampling of the ground-truth mesh and nearest-neighbor queries into
    the submitted scan.
    """
    scan_points = np.asarray(scan_points, dtype=float).reshape(-1, 3)
    scan_points = scan_points[np.all(np.isfinite(scan_points), axis=1)]
    if len(scan_points) == 0:
        raise ValueError("The submitted scan contains no finite points.")
    if sample_count <= 0:
        raise ValueError("sample_count must be positive.")

    point_errors = point_to_surface_distances(ground_truth_mesh, scan_points)
    scored_mask = point_errors <= max_scored_error_m
    scored_errors = point_errors[scored_mask]
    if len(scored_errors) == 0:
        point_rms = None
        point_mean = None
    else:
        point_rms = float(np.sqrt(np.mean(np.square(scored_errors))))
        point_mean = float(np.mean(scored_errors))

    surface_samples, _ = trimesh.sample.sample_surface(
        ground_truth_mesh, sample_count, seed=seed
    )
    scan_tree = cKDTree(scan_points)
    sample_distances, _ = scan_tree.query(surface_samples, k=1, workers=-1)
    covered_count = int(np.count_nonzero(sample_distances <= coverage_tolerance_m))
    coverage_fraction = covered_count / float(sample_count)
    covered_100mm_count = int(np.count_nonzero(sample_distances <= max_scored_error_m))

    return {
        "method": "offline_ground_truth_mesh_nearest_surface_and_sampled_coverage",
        "scan_point_count": int(len(scan_points)),
        "points_within_100mm_for_rms": int(np.count_nonzero(scored_mask)),
        "points_excluded_over_100mm": int(len(scan_points) - np.count_nonzero(scored_mask)),
        "point_to_surface_rms_m": point_rms,
        "point_to_surface_mean_m": point_mean,
        "point_to_surface_percentiles_m": {
            "p50": float(np.percentile(point_errors, 50)),
            "p90": float(np.percentile(point_errors, 90)),
            "p95": float(np.percentile(point_errors, 95)),
            "p99": float(np.percentile(point_errors, 99)),
            "max": float(np.max(point_errors)),
        },
        "surface_coverage_tolerance_m": float(coverage_tolerance_m),
        "surface_samples": int(sample_count),
        "surface_samples_covered": covered_count,
        "surface_coverage_percent_sampled": 100.0 * coverage_fraction,
        "surface_coverage_100mm_percent_sampled": (
            100.0 * covered_100mm_count / float(sample_count)
        ),
        "surface_samples_covered_100mm": covered_100mm_count,
        "surface_coverage_sampling_standard_error_percent": (
            100.0 * np.sqrt(coverage_fraction * (1.0 - coverage_fraction) / sample_count)
        ),
        "scoring_note": (
            "Point RMS includes scan points up to and including 100 mm from "
            "the surface; points beyond 100 mm are excluded. Surface coverage "
            "is estimated by uniform-area sampling at both the 3 mm challenge "
            "threshold and the 100 mm diagnostic threshold."
        ),
    }
