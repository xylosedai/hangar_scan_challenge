"""Rover localisation while driving: wheel odometry + gyro, corrected against the hangar map.

Odometry drifts, so each lidar sweep is matched to the known hangar mesh
(point-to-plane fit of x, y and heading). Returns from the unknown object do not
lie on the hangar mesh and are gated out. This estimate is used to steer only;
stitching uses the pose solved from surveyed targets at each stop.
"""

import numpy as np
import open3d as o3d


def yaw_matrix(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class Localiser:
    def __init__(self, hangar_map, position, yaw):
        self.scene = hangar_map.scene
        self.position = np.array(position[:2], float)      # of the lift column axis
        self.yaw = float(yaw)

    def reset(self, position, yaw):
        self.position, self.yaw = np.array(position[:2], float), float(yaw)

    def turn(self, gyro_delta):
        self.yaw += gyro_delta

    def drive(self, odometry_distance):
        self.position += odometry_distance * np.array([np.cos(self.yaw), np.sin(self.yaw)])

    def correct(self, points, mount):
        """Refine the pose from one sweep (sensor frame). Returns False if the fit is unusable."""
        points = points[::max(1, len(points) // 4000)]
        position, yaw = self.position.copy(), self.yaw
        # a heading error moves far returns further, so the match gate widens with range
        spread = 1.0 + np.linalg.norm(points, axis=1) / 15.0
        for gate in (0.6, 0.4, 0.25, 0.15, 0.1, 0.08, 0.06, 0.05, 0.05, 0.05):
            rotation = yaw_matrix(yaw)
            centre = np.array([position[0], position[1], 0.0])
            world = points @ rotation.T + centre + rotation @ mount
            found = self.scene.compute_closest_points(o3d.core.Tensor(world.astype(np.float32)))
            near = found["points"].numpy()
            normal = found["primitive_normals"].numpy()
            offset = world - near
            keep = (np.linalg.norm(offset, axis=1) < gate * spread) & (np.abs(normal[:, 2]) < 0.5)
            if keep.sum() < 100:
                return False
            n, w = normal[keep], world[keep]
            residual = np.einsum("ij,ij->i", n, offset[keep])
            arm = w - centre
            jacobian = np.stack([n[:, 0], n[:, 1], n[:, 1] * arm[:, 0] - n[:, 0] * arm[:, 1]], 1)
            weight = 1.0 / np.maximum(1.0, np.abs(residual) / 0.03)          # Huber
            normal_matrix = jacobian.T @ (jacobian * weight[:, None])
            if np.linalg.eigvalsh(normal_matrix[:2, :2])[0] < 20:            # walls in one direction only
                return False
            step = np.linalg.solve(normal_matrix + np.eye(3), -jacobian.T @ (weight * residual))
            position += step[:2]
            yaw += step[2]
        if np.linalg.norm(position - self.position) > 0.5:
            return False
        self.position, self.yaw = position, yaw
        return True
