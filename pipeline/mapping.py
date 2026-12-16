"""The pipeline's belief about the scene, built only from sensor returns."""

import numpy as np
import open3d as o3d
from scipy import ndimage
from scipy.spatial import cKDTree

from pipeline.mesh_utils import split_long_triangles



def voxel_keys(points, size):
    q = np.floor(points / size).astype(np.int64) + (1 << 20)
    return (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]


def first_per_key(keys):
    order = np.argsort(keys)
    ordered = keys[order]
    first = np.ones(len(keys), bool)
    first[1:] = ordered[1:] != ordered[:-1]
    return order[first]


class HangarMap:
    """The known map: removes hangar returns and gives static floor obstacles."""

    def __init__(self, mesh):
        self.bounds = np.asarray(mesh.bounds, float)
        mesh = split_long_triangles(mesh)
        self.scene = o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(
            o3d.core.Tensor(np.asarray(mesh.vertices, np.float32)),
            o3d.core.Tensor(np.asarray(mesh.faces, np.uint32)))
        samples, _ = mesh.sample(400_000, return_index=True)
        self.obstacles = np.asarray(samples)[(samples[:, 2] > 0.08) & (samples[:, 2] < 1.9)]

    def foreground(self, points, tolerance, floor_tolerance=None):
        """Points that are not explained by the hangar.

        `tolerance` applies next to walls and structure. Where the floor is the
        nearest hangar surface, the tighter `floor_tolerance` keeps flat parts.
        """
        floor_tolerance = tolerance if floor_tolerance is None else floor_tolerance
        if not len(points):
            return points
        inside = np.all((points[:, :2] > self.bounds[0, :2] + 0.3)
                        & (points[:, :2] < self.bounds[1, :2] - 0.3), axis=1)
        points = points[inside & (points[:, 2] > floor_tolerance)]
        if not len(points):
            return points
        d = self.scene.compute_distance(o3d.core.Tensor(points.astype(np.float32))).numpy()
        floor_is_nearest = d >= points[:, 2] - 0.003
        return points[(d > tolerance) | floor_is_nearest]


def remove_isolated(points, radius, neighbours=3):
    if len(points) <= neighbours:
        return points[:0]
    tree = cKDTree(points)
    d, _ = tree.query(points, k=neighbours + 1, distance_upper_bound=radius)
    return points[np.isfinite(d[:, -1])]


class SurfaceMap:
    """Voxelised observed surface with normals and estimated remaining coverage."""

    def __init__(self, voxel):
        self.voxel = voxel
        self.keys = np.empty(0, np.int64)
        self.points = np.empty((0, 3))
        self.view = np.empty((0, 3))      # direction towards the first sensor that saw it
        self.open = np.empty(0)           # estimated fraction still not covered
        self.normals = np.empty((0, 3))

    def add(self, points, sensor_position, history=()):
        if not len(points):
            return 0
        keys = voxel_keys(points, self.voxel)
        chosen = first_per_key(keys)
        chosen = chosen[~np.isin(keys[chosen], self.keys)]
        if not len(chosen):
            return 0
        new = points[chosen]
        view = sensor_position - new
        view /= np.linalg.norm(view, axis=1, keepdims=True)
        self.keys = np.concatenate([self.keys, keys[chosen]])
        self.points = np.concatenate([self.points, new])
        self.view = np.concatenate([self.view, view])
        self.open = np.concatenate([self.open, np.ones(len(new))])
        return len(chosen)

    def update_normals(self):
        n = len(self.points)
        if n < 8:
            self.normals = self.view.copy()
            return
        tree = cKDTree(self.points)
        _, idx = tree.query(self.points, k=min(12, n), workers=-1)
        nb = self.points[idx]
        nb = nb - nb.mean(axis=1, keepdims=True)
        _, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", nb, nb))
        normals = vectors[:, :, 0]
        flip = np.einsum("ij,ij->i", normals, self.view) < 0
        normals[flip] *= -1
        self.normals = normals

    def clusters(self):
        """Connected groups of voxels, largest first."""
        if not len(self.points):
            return []
        cell = np.floor(self.points / (self.voxel * 4)).astype(int)
        cell -= cell.min(0)
        grid = np.zeros(cell.max(0) + 1, bool)
        grid[tuple(cell.T)] = True
        labels, _ = ndimage.label(grid, structure=np.ones((3, 3, 3)))
        label = labels[tuple(cell.T)]
        ids, counts = np.unique(label, return_counts=True)
        return [np.flatnonzero(label == i) for i in ids[np.argsort(-counts)]]

    def occluder(self):
        """Raycasting scene made of one cube per occupied voxel."""
        size = max(self.voxel, 0.05)
        cells = np.unique(np.floor(self.points / size).astype(np.int64), axis=0)
        corners = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)])
        faces = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
                          [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
        vertices = ((cells[:, None, :] + corners[None]) * size).reshape(-1, 3)
        triangles = (faces[None] + 8 * np.arange(len(cells))[:, None, None]).reshape(-1, 3)
        scene = o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.core.Tensor(vertices.astype(np.float32)),
                            o3d.core.Tensor(triangles.astype(np.uint32)))
        return scene, size
