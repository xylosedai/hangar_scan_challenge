"""Shared mesh preparation."""

import numpy as np
import trimesh


def split_long_triangles(mesh, max_edge=2.0):
    """Subdivide a mesh without moving its surface.

    Open3D's single-precision closest-point query is off by several centimetres
    on very long thin triangles (the hangar STL has edges over 100 m).
    """
    vertices, faces = trimesh.remesh.subdivide_to_size(
        mesh.vertices, mesh.faces, max_edge=max_edge, max_iter=20)
    return trimesh.Trimesh(np.asarray(vertices), np.asarray(faces), process=False)
