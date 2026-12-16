"""Write a self-contained 3D replay (replay.html) of one mission."""

import base64
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import open3d as o3d
import trimesh

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "assets/models"
URDF = ROOT / "assets/urdf"


def read_urdf(path):
    """Links, meshes and joints of a URDF, in the form the replay page draws them."""
    robot = ET.parse(path).getroot()
    numbers = lambda element, key, default: [float(v) for v in element.get(key, default).split()] \
        if element is not None else [float(v) for v in default.split()]
    links = {}
    for link in robot.findall("link"):
        visuals = []
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            file = (path.parent / mesh.get("filename")).resolve()
            colour = numbers(visual.find("material/color"), "rgba", "0.5 0.5 0.5 1")
            visuals.append({"model": str(file.relative_to(MODELS))[:-4].replace("/", "_"),
                            "rgb": colour[:3], "scale": numbers(mesh, "scale", "1 1 1")})
        links[link.get("name")] = visuals
    joints = [{"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
               "child": j.find("child").get("link"),
               "xyz": numbers(j.find("origin"), "xyz", "0 0 0"), "rpy": numbers(j.find("origin"), "rpy", "0 0 0"),
               "axis": numbers(j.find("axis"), "xyz", "1 0 0"),
               "mimic": None if j.find("mimic") is None else j.find("mimic").get("joint")}
              for j in robot.findall("joint")]
    return {"links": links, "joints": joints}


def b64(array):
    return base64.b64encode(np.ascontiguousarray(array, "<f4").tobytes()).decode("ascii")


def soup(mesh):
    return b64(mesh.triangles.reshape(-1, 3))


def thin(mesh, faces):
    if len(mesh.faces) <= faces:
        return mesh
    o = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(mesh.vertices),
                                  o3d.utility.Vector3iVector(mesh.faces))
    o.remove_duplicated_vertices()
    o = o.simplify_quadric_decimation(faces)
    return trimesh.Trimesh(np.asarray(o.vertices), np.asarray(o.triangles), process=False)


def build_replay(path, mission, agents, cloud):
    cfg = mission.cfg
    hangar, obj = mission.world.replay_meshes()
    models = {file[:-4].replace("/", "_"): soup(trimesh.load_mesh(MODELS / file, process=False))
              for file in sorted(str(f.relative_to(MODELS)) for f in MODELS.rglob("*.stl"))}
    end = max(a.time for a in agents)
    robots = mission.plant.robots
    half = (hangar.bounds[1] - hangar.bounds[0])[:2] / 2
    data = {
        "duration": round(float(end), 1),
        "models": models,
        "hangar": soup(hangar),
        "object": soup(thin(obj, 30000)),
        "cloud": b64(cloud),
        "targets": b64(mission.world.targets_true),
        "half": np.round(half, 2).tolist(),
        "discovery": mission.discovery_time,
        "urdf": {"rover": read_urdf(URDF / "husky_a300_scan_rover.urdf"),
                 "fixed": read_urdf(URDF / "faro_focus_roof_scanner.urdf")},
        "roof": {name: round(roof, 3) for name, roof in mission.roof.items()},
        "plate_top": cfg["overhead_mount"]["plate_top_above_centre_m"],
        "clamp_height": cfg["overhead_mount"]["clamp_height_m"],
        "rover": {k: cfg["rover"][k] for k in ("chassis_offset_m", "column_base_z_m", "lidar_mount_m",
                                               "scanner_low_m", "lidar_blind_rear_deg")},
        # where the hardware really went (simulator truth), and the paths the software planned
        "agents": [{"name": a.name, "kind": a.kind, "track": robots[a.name].track} for a in agents],
        "plans": mission.plans,
        "stations": [{"agent": s["agent"], "start": s["start_s"], "scan": s["scan_s"],
                      "p": s["estimated_position_m"], "fit": s["target_fit_rms_mm"]}
                     for s in mission.stations],
        "collisions": mission.plant.collisions,
    }
    html = (ROOT / "replay/template.html").read_text()
    Path(path).write_text(html.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"))))
