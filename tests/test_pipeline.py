import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from pipeline.export import export_ply, reconstruct_world_points
from simulation.lidar import LidarSpec, lidar_rays, range_noise_sigma


class PipelineTests(unittest.TestCase):
    def test_reconstruction_uses_estimated_sensor_pose(self):
        local_points = np.array([[1.0, 2.0, 3.0], [-1.0, 0.5, 0.0]])
        angle = np.pi / 2.0
        rotation = np.array(
            [[np.cos(angle), -np.sin(angle), 0.0],
             [np.sin(angle), np.cos(angle), 0.0],
             [0.0, 0.0, 1.0]]
        )
        position = np.array([4.0, -2.0, 1.0])

        world_points = reconstruct_world_points(local_points, position, rotation)

        np.testing.assert_allclose(world_points, local_points @ rotation.T + position)

    def test_empty_reconstruction_has_point_cloud_shape(self):
        result = reconstruct_world_points([], np.zeros(3), np.eye(3))
        self.assertEqual(result.shape, (0, 3))

    def test_lidar_grid_matches_configured_resolution(self):
        spec = LidarSpec(channel_count=4, horizontal_samples=8)
        origins, directions = lidar_rays(np.zeros(3), np.eye(3), spec)

        self.assertEqual(origins.shape, (32, 3))
        self.assertEqual(directions.shape, (32, 3))
        np.testing.assert_allclose(np.linalg.norm(directions, axis=1), 1.0)

    def test_range_banded_lidar_uncertainty_uses_distance_bins(self):
        spec = LidarSpec(
            range_noise_distance_edges_m=(1.0, 20.0, 50.0),
            range_noise_sigma_by_band_m=(0.007, 0.010, 0.020, 0.050),
        )
        np.testing.assert_allclose(
            range_noise_sigma(np.array([0.5, 5.0, 30.0, 60.0]), spec),
            [0.007, 0.010, 0.020, 0.050],
        )

    def test_export_writes_only_supplied_measurement_points(self):
        points = np.array([[1.0, 2.0, 3.0], [-4.0, 5.0, 6.0]])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scan.ply"
            count = export_ply(points, path)
            loaded = trimesh.load(path, process=False)

        self.assertEqual(count, 2)
        np.testing.assert_allclose(np.asarray(loaded.vertices), points)


if __name__ == "__main__":
    unittest.main()
