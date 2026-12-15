"""Write a self-contained 3D replay (replay.html) of one mission."""

import base64
import json
from pathlib import Path

import numpy as np
import open3d as o3d
import trimesh

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "assets/models"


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
    models = {name: soup(trimesh.load_mesh(MODELS / file, process=False)) for name, file in {
        "chassis": "husky_a300/chassis.stl", "wheel_left": "husky_a300/wheel_left.stl",
        "wheel_right": "husky_a300/wheel_right.stl", "os1": "ouster_os1/os1.stl",
        "faro": "faro_focus/faro_focus.stl"}.items()}
    end = max(a.time for a in agents)
    data = {
        "duration": round(float(end), 1),
        "models": models,
        "hangar": soup(hangar),
        "object": soup(thin(obj, 30000)),
        "cloud": b64(cloud),
        "targets": b64(mission.world.targets_true),
        "fixed": cfg["fixed_lidar"]["positions_m"],
        "fixed_vfov": cfg["fixed_lidar"]["vertical_fov_deg"],
        "bridge_z": cfg["crane"]["bridge_z_m"],
        "y_limits": cfg["crane"]["y_limits_m"],
        "rover_scanner_z": cfg["rover"]["scanner_height_m"],
        "agents": [{"name": a.name, "kind": a.kind, "track": a.track} for a in agents],
        "stations": [{"agent": s["agent"], "start": s["start_s"], "scan": s["scan_s"],
                      "p": s["estimated_position_m"], "fit": s["target_fit_rms_mm"]}
                     for s in mission.stations],
        "collisions": mission.collisions,
    }
    html = (ROOT / "replay/template.html").read_text()
    Path(path).write_text(html.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"))))
