"""One-off converter: product meshes -> compact STL files used by the replay.

Husky A300 and Ouster OS1 meshes come from github.com/clearpathrobotics
(clearpath_common, BSD-3-Clause). No public CAD exists for the FARO Focus, so it
is modelled here from its datasheet dimensions (230 x 183 x 103 mm).
"""
import shutil
import sys
from pathlib import Path

import numpy as np
import open3d as o3d
import trimesh

SRC = Path(sys.argv[1])
OUT = Path(__file__).resolve().parents[1] / "assets/models"


def load(path):
    loaded = trimesh.load(path, force="scene")
    return trimesh.util.concatenate(loaded.dump())


def simplify(mesh, faces):
    if len(mesh.faces) <= faces:
        return mesh
    o = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(mesh.vertices),
                                  o3d.utility.Vector3iVector(mesh.faces))
    o.remove_duplicated_vertices()
    o = o.simplify_quadric_decimation(faces)
    return trimesh.Trimesh(np.asarray(o.vertices), np.asarray(o.triangles), process=False)


def save(mesh, name):
    path = OUT / name
    path.parent.mkdir(parents=True, exist_ok=True)
    mesh.export(path)
    print(name, len(mesh.faces), np.round(mesh.bounds, 3).tolist())


meshes = SRC / "clearpath_platform_description/meshes/a300"
save(simplify(load(meshes / "chassis.dae"), 7000), "husky_a300/chassis.stl")
for side in ("left", "right"):
    save(simplify(load(meshes / f"drivetrain/wheels/outdoor_{side}.stl"), 1500), f"husky_a300/wheel_{side}.stl")
ouster = SRC / "clearpath_sensors_description/meshes/ouster"
parts = [load(ouster / f"os1_{p}.dae") for p in ("base", "lidar", "halo")]
save(simplify(trimesh.util.concatenate(parts), 5000), "ouster_os1/os1.stl")
shutil.copy(SRC / "LICENSE", OUT / "husky_a300/LICENSE")
shutil.copy(SRC / "LICENSE", OUT / "ouster_os1/LICENSE")


def box(size, centre):
    m = trimesh.creation.box(size)
    m.apply_translation(centre)
    return m


def cylinder(radius, height, centre, axis):
    m = trimesh.creation.cylinder(radius, height, sections=32)
    if axis == "x":
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    m.apply_translation(centre)
    return m


# Origin at the mirror centre; 0.230 wide (y), 0.103 deep (x), 0.183 tall (z).
faro = [
    box((0.103, 0.072, 0.150), (0, 0.079, 0.002)),             # battery / touchscreen side
    box((0.103, 0.064, 0.150), (0, -0.083, 0.002)),            # electronics side
    box((0.103, 0.230, 0.030), (0, 0, -0.088)),                # base deck
    box((0.070, 0.050, 0.014), (0, 0.079, 0.083)),             # top caps / handle mounts
    box((0.070, 0.044, 0.014), (0, -0.083, 0.083)),
    box((0.004, 0.056, 0.080), (0.053, 0.079, 0.012)),         # touchscreen
    cylinder(0.040, 0.016, (0, 0.036, 0), "x"),
    cylinder(0.040, 0.016, (0, -0.044, 0), "x"),
    cylinder(0.030, 0.050, (0, -0.004, 0), "x"),               # rotating mirror drum
    cylinder(0.045, 0.022, (0, 0, -0.114), "z"),               # quick-release foot
]
save(trimesh.util.concatenate(faro), "faro_focus/faro_focus.stl")
