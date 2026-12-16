"""One-off converter: product meshes -> compact STL files used by the replay.

Husky A300 and Ouster OS1 meshes come from github.com/clearpathrobotics
(clearpath_common, BSD-3-Clause); the Ewellix lift column links from
clearpathrobotics/ewellix_lift_common (BSD-3-Clause). No public CAD exists for
the FARO Focus, so it is modelled here from its datasheet dimensions
(230 x 183 x 103 mm). The overhead mounts are modelled here: the column from its published pipe size
and length, the beam clamp approximately (no dimension drawing was found) and the custom scanner plate.

    python tools/build_models.py <clearpath_common> <ewellix_lift_common>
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
    save(simplify(load(meshes / f"drivetrain/wheels/outdoor_{side}.stl"), 8000), f"husky_a300/wheel_{side}.stl")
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


# Ewellix LIFTKIT: official links, placed as the URDF places them (mesh shifted so each starts at z=0).
ewellix = Path(sys.argv[2])
meshes = ewellix / "ewellix_description/meshes/tlt600"
for part, file, faces in (("plate", "plate.stl", 600), ("base", "short/base.stl", 3300),
                          ("lower", "short/lower.stl", 2600), ("upper", "short/upper.stl", 900)):
    mesh = load(meshes / file)
    mesh.apply_translation([0, 0, -mesh.bounds[0, 2]])
    save(simplify(mesh, faces), f"ewellix_lift/{part}.stl")
shutil.copy(ewellix / "LICENSE", OUT / "ewellix_lift/LICENSE")


def box(size, centre):
    m = trimesh.creation.box(size)
    m.apply_translation(centre)
    return m


def rounded(size, centre, r=0.012):
    """Box with rounded edges and corners."""
    ball = trimesh.creation.icosphere(subdivisions=2, radius=r).vertices
    inner = np.array(size) / 2 - r
    corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * inner
    cloud = (corners[:, None, :] + ball[None]).reshape(-1, 3) + centre
    return trimesh.convex.convex_hull(cloud)


def cylinder(radius, height, centre, axis="z", sections=28):
    m = trimesh.creation.cylinder(radius, height, sections=sections)
    if axis != "z":
        m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0] if axis == "x" else [1, 0, 0]))
    m.apply_translation(centre)
    return m


def join(*parts):
    return trimesh.util.concatenate(list(parts))


# ---- FARO Focus Premium: fixed foot, turning head, spinning mirror. Origin at the mirror centre.
save(join(cylinder(0.050, 0.012, (0, 0, -0.119)), cylinder(0.032, 0.014, (0, 0, -0.108), sections=6),
          cylinder(0.042, 0.006, (0, 0, -0.103))), "faro_focus/foot.stl")
save(join(
    rounded((0.103, 0.074, 0.158), (0, 0.078, -0.006), 0.016),     # battery / touchscreen tower
    rounded((0.103, 0.066, 0.158), (0, -0.082, -0.006), 0.016),    # electronics tower
    rounded((0.103, 0.230, 0.030), (0, 0, -0.087), 0.010),         # base deck
    cylinder(0.042, 0.018, (0, 0.034, 0), "x" if False else "y"),  # mirror bearing
    cylinder(0.036, 0.014, (0, -0.043, 0), "y"),                   # drive motor face
    cylinder(0.006, 0.030, (0, 0.070, 0.084)), cylinder(0.006, 0.030, (0, -0.072, 0.084)),  # handle posts
    cylinder(0.008, 0.150, (0, -0.001, 0.099), "y"),               # carrying handle
    rounded((0.040, 0.040, 0.012), (0, 0.092, 0.078), 0.004),      # GNSS / sensor cap
), "faro_focus/head.stl")
save(join(box((0.003, 0.056, 0.076), (0.0522, 0.078, 0.004)),      # touchscreen
          cylinder(0.011, 0.006, (0.053, -0.082, 0.040), "x"),     # camera window
          cylinder(0.006, 0.006, (0.053, -0.082, 0.010), "x")), "faro_focus/glass.stl")


def mirror(radius=0.030, back=-0.030, sections=32):
    """Mirror drum on the horizontal axis (y), its face cut at 45 degrees."""
    a = np.linspace(0, 2 * np.pi, sections, endpoint=False)
    x, z = radius * np.cos(a), radius * np.sin(a)
    rear = np.stack([x, np.full(sections, back), z], 1)
    front = np.stack([x, z * 0.9, z], 1)                           # slanted reflecting face
    return trimesh.convex.convex_hull(np.vstack([rear, front]))


save(mirror(), "faro_focus/mirror.stl")

# ---- rover brackets ----------------------------------------------------------
save(join(box((0.14, 0.14, 0.008), (0, 0, 0.004)), box((0.12, 0.12, 0.008), (0, 0, 0.071)),
          *[cylinder(0.009, 0.064, (x, y, 0.037)) for x in (-0.045, 0.045) for y in (-0.045, 0.045)]),
     "brackets/lift_adapter.stl")                                  # 75 mm spacer and quick-release plate
save(join(box((0.11, 0.11, 0.008), (0, 0, -0.004)), box((0.012, 0.10, 0.135), (-0.035, 0, -0.0755)),
          box((0.012, 0.10, 0.135), (0.035, 0, -0.0755)), box((0.082, 0.10, 0.008), (0, 0, -0.139))),
     "brackets/lidar_post.stl")                                    # origin on the top plate

# ---- overhead mount (origin of each part: its lower face, on the column axis) -------------
# Chief CMS0810 column, 1.5 in NPT (48.3 mm) pipe, drawn 1 m long and scaled to each drop
save(cylinder(0.0242, 1.0, (0, 0, 0.5), "z"), "overhead_mount/column.stl")
# Chief CMA360 I-beam clamp: two jaws on a carrier plate (approximate shape)
save(join(box((0.30, 0.16, 0.012), (0, 0, 0.040)), cylinder(0.035, 0.040, (0, 0, 0.020), "z"),
          *[box((0.030, 0.16, 0.060), (x, 0, 0.070)) for x in (-0.11, 0.11)],
          *[box((0.050, 0.16, 0.012), (x, 0, 0.094)) for x in (-0.085, 0.085)]), "overhead_mount/clamp.stl")
# custom plate to the scanner's 3/8-16 thread and four M5 holes, with a 1.5 in NPT collar
save(join(box((0.16, 0.12, 0.012), (0, 0, 0.006)), cylinder(0.034, 0.045, (0, 0, 0.0345), "z")),
     "overhead_mount/plate.stl")
