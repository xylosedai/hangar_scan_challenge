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
    """Body frame origin: the lift column axis, on the floor. +X is forward."""

    def __init__(self, cfg):
        r = cfg["rover"]
        half_l, half_w, off = r["length_m"] / 2, r["width_m"] / 2, r["chassis_offset_m"]
        self.base = r["column_base_z_m"]
        x, _, z = r["lidar_mount_m"]
        self.chassis = box_points((off - half_l, -half_w, 0.06), (off + half_l, half_w, 0.39))
        self.lidar = box_points((x - 0.055, -0.055, z - 0.06), (x + 0.055, 0.055, z + 0.04), 0.04)
        self.head = box_points((-0.12, -0.12, -0.13), (0.12, 0.12, 0.11))       # scanner

    def parts(self, xy, yaw, z):
        """{part name: surface points}; z is the current scanner height set by the lift."""
        column = box_points((-0.085, -0.085, self.base), (0.085, 0.085, max(z - 0.12, self.base + 0.1)))
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        shift = np.array([xy[0], xy[1], 0.0])
        local = {"chassis": self.chassis, "lift column": column, "OS1 lidar": self.lidar,
                 "FARO scanner": self.head + [0, 0, z]}
        return {name: points @ rotation.T + shift for name, points in local.items()}

    def points(self, xy, yaw, z=1.47):
        return np.vstack(list(self.parts(xy, yaw, z).values()))


class CraneBody:
    def __init__(self, cfg):
        c = cfg["crane"]
        self.z = c["bridge_z_m"]
        self.radius = c["mast_radius_m"]
        y0, y1 = c["y_limits_m"]
        self.girder = box_points((-0.2, y0 - 1.5, self.z - 0.3), (0.2, y1 + 1.5, self.z + 0.3), 0.25)
        self.ends = np.vstack([box_points((-1.0, y - 0.15, self.z - 0.2), (1.0, y + 0.15, self.z + 0.45))
                               for y in (y0 - 1.5, y1 + 1.5)])
        self.trolley = box_points((-0.4, -0.35, self.z - 0.75), (0.4, 0.35, self.z - 0.3))
        self.head = box_points((-0.12, -0.12, -0.11), (0.12, 0.12, 0.13), 0.07)

    def parts(self, position):
        x, y, z = position
        mast = box_points((x - self.radius, y - self.radius, min(z + 0.13, self.z - 0.76)),
                          (x + self.radius, y + self.radius, self.z - 0.75), 0.2)
        return {"bridge girder": self.girder + [x, 0, 0], "end trucks": self.ends + [x, 0, 0],
                "trolley": self.trolley + [x, y, 0], "mast": mast, "FARO scanner": self.head + [x, y, z]}
