"""Surface sample points of each platform, used for collision detection."""

import numpy as np


def box_points(low, high, spacing=0.1):
    axes = [np.linspace(a, b, max(int(np.ceil((b - a) / spacing)) + 1, 2)) for a, b in zip(low, high)]
    faces = []
    for k in range(3):
        for value in (low[k], high[k]):
            grid = [np.array([value]) if i == k else axes[i] for i in range(3)]
            faces.append(np.stack(np.meshgrid(*grid), -1).reshape(-1, 3))
    return np.vstack(faces)


class RoverBody:
    def __init__(self, cfg):
        r = cfg["rover"]
        half_l, half_w = r["length_m"] / 2, r["width_m"] / 2
        self.chassis = box_points((-half_l, -half_w, 0.06), (half_l, half_w, 0.45))
        self.head = box_points((-0.12, -0.12, -0.12), (0.12, 0.12, 0.20))       # scanner

    def points(self, xy, yaw, z=1.45):
        """z is the current scanner height set by the lift column."""
        column = box_points((-0.08, -0.08, 0.15), (0.08, 0.08, max(z - 0.12, 0.46)))
        local = np.vstack([self.chassis, column, self.head + [0, 0, z]])
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        return local @ rotation.T + np.array([xy[0], xy[1], 0.0])


class CraneBody:
    def __init__(self, cfg):
        c = cfg["crane"]
        self.z = c["bridge_z_m"]
        self.radius = c["mast_radius_m"]
        y0, y1 = c["y_limits_m"]
        self.girder = box_points((-0.2, y0 - 1.5, self.z - 0.3), (0.2, y1 + 1.5, self.z + 0.3), 0.25)
        self.head = box_points((-0.13, -0.13, -0.2), (0.13, 0.13, 0.2), 0.07)

    def points(self, position):
        x, y, z = position
        mast = box_points((x - self.radius, y - self.radius, min(z + 0.2, self.z - 0.31)),
                          (x + self.radius, y + self.radius, self.z - 0.3), 0.2)
        return np.vstack([self.girder + [x, 0, 0], mast, self.head + [x, y, z]])
