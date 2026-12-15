import unittest

import numpy as np
import trimesh

from evaluation.scoring import evaluate_point_cloud
from pipeline.estimate import estimate_object_geometry
from pipeline.viewpoint_planner import select_next_viewpoint
from simulation.staging import stage_object_on_hangar_floor


class StagingAndScoringTests(unittest.TestCase):
    @staticmethod
    def make_hangar():
        hangar = trimesh.creation.box(extents=[20.0, 18.0, 30.0])
        hangar.apply_translation([0.0, 0.0, 15.0])
        return hangar

    def test_staging_is_seeded_and_keeps_mesh_inside_floor_bounds(self):
        hangar = self.make_hangar()
        obj = trimesh.creation.box(extents=[4.0, 3.0, 2.0])
        first, _ = stage_object_on_hangar_floor(
            obj, hangar, np.random.default_rng(12)
        )
        second, _ = stage_object_on_hangar_floor(
            obj, hangar, np.random.default_rng(12)
        )

        np.testing.assert_allclose(first.vertices, second.vertices)
        self.assertGreaterEqual(first.bounds[0, 0], -9.000001)
        self.assertLessEqual(first.bounds[1, 0], 9.000001)
        self.assertGreaterEqual(first.bounds[0, 1], -8.000001)
        self.assertLessEqual(first.bounds[1, 1], 8.000001)
        self.assertAlmostEqual(first.bounds[0, 2], 0.0, places=6)

    def test_different_seeds_sample_distinct_feasible_floor_locations(self):
        hangar = self.make_hangar()
        obj = trimesh.creation.box(extents=[2.0, 1.0, 1.0])
        centers = []
        for seed in range(8):
            staged, _ = stage_object_on_hangar_floor(
                obj, hangar, np.random.default_rng(seed)
            )
            centers.append(staged.bounding_box.centroid[:2])

        centers = np.asarray(centers)
        self.assertGreater(np.ptp(centers[:, 0]), 5.0)
        self.assertGreater(np.ptp(centers[:, 1]), 5.0)

    def test_large_infeasible_object_fails_instead_of_crossing_walls(self):
        hangar = self.make_hangar()
        obj = trimesh.creation.box(extents=[22.0, 22.0, 2.0])
        with self.assertRaisesRegex(ValueError, "feasible object orientation"):
            stage_object_on_hangar_floor(obj, hangar, np.random.default_rng(1))

    def test_viewpoint_planner_uses_observed_cloud_and_returns_in_hangar(self):
        mesh = trimesh.creation.box(extents=[8.0, 4.0, 3.0])
        points, _ = trimesh.sample.sample_surface(mesh, 3000, seed=3)
        geometry = estimate_object_geometry(points)
        bounds = np.array([[-40.5, -36.5, -0.5], [40.5, 36.5, 31.5]])
        existing = [
            [-38.0, -34.0, 20.0], [38.0, -34.0, 20.0],
            [-38.0, 34.0, 20.0], [38.0, 34.0, 20.0],
        ]

        position, score = select_next_viewpoint(
            geometry, points, existing, bounds, vertical_fov_deg=45.0
        )

        self.assertTrue(np.all(position >= bounds[0]))
        self.assertTrue(np.all(position <= bounds[1]))
        self.assertGreater(score["heuristic_score"], 0.0)
        self.assertEqual(len(score["face_occupancy_fraction"]), 6)

    def test_evaluator_reports_surface_error_and_3mm_coverage(self):
        mesh = trimesh.creation.box(extents=[2.0, 1.0, 0.5])
        points, _ = trimesh.sample.sample_surface(mesh, 2000, seed=5)

        result = evaluate_point_cloud(mesh, points, sample_count=2000, seed=5)

        self.assertAlmostEqual(result["point_to_surface_rms_m"], 0.0, places=6)
        self.assertEqual(result["surface_samples_covered"], 2000)
        self.assertAlmostEqual(result["surface_coverage_percent_sampled"], 100.0)
        self.assertAlmostEqual(result["surface_coverage_100mm_percent_sampled"], 100.0)
        self.assertEqual(result["points_excluded_over_100mm"], 0)
        self.assertEqual(
            sum(region["surface_samples"] for region in result["region_breakdown"].values()),
            2000,
        )


if __name__ == "__main__":
    unittest.main()
