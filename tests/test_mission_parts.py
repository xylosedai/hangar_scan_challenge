import numpy as np
import trimesh
import yaml
from pathlib import Path

from pipeline.merge import TiledCloud
from pipeline.resection import resect
from simulation.robots import RoverBody
from simulation.world import World

ROOT = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((ROOT / "config/system.yaml").read_text())


def test_resection_recovers_a_known_pose():
    rng = np.random.default_rng(0)
    world = rng.uniform(-30, 30, (20, 3))
    angle = 0.7
    rotation = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
    position = np.array([3.0, -4.0, 1.3])
    local = (world - position) @ rotation
    found = resect(np.arange(20), local, world)
    assert np.allclose(found[0], position, atol=1e-6) and np.allclose(found[1], rotation, atol=1e-6)


def test_merge_keeps_one_real_point_per_voxel(tmp_path):
    rng = np.random.default_rng(1)
    points = rng.uniform(-5, 5, (20000, 3)).astype(np.float32)
    cloud = TiledCloud(0.5, workdir=tmp_path)
    cloud.add(points)
    cloud.add(points)
    stored = cloud.sample(10 ** 9)
    assert len(stored) == len(np.unique(np.floor(points / 0.5), axis=0))
    assert set(map(tuple, stored)) <= set(map(tuple, points))


def test_collision_oracle_detects_a_rover_inside_the_object(tmp_path):
    path = tmp_path / "block.stl"
    trimesh.creation.box((3, 3, 2)).export(path)
    world = World(ROOT / "assets/Hangar_model.stl", path, 1, CONFIG)
    obj = world.ground_truth_object()
    body = RoverBody(CONFIG)
    centre = obj.bounds.mean(0)
    edge = [obj.bounds[0, 0], centre[1]]
    assert world.contact(body.points(edge, 0.0, 1.45), 0.01)[0].any()
    clear = [centre[0] + (6 if centre[0] < 0 else -6), centre[1]]
    assert not world.contact(body.points(clear, 0.0), 0.01)[0].any()


def test_pipeline_never_imports_the_truth_side():
    for source in (ROOT / "pipeline").glob("*.py"):
        text = source.read_text()
        assert "simulation.world" not in text and "ground_truth" not in text, source.name


def test_two_rovers_crossing_are_reported():
    from simulation.robot_contacts import find_robot_contacts
    a = [[0, 0, 0, 0.85, 0], [10, 10, 0, 0.85, 0]]
    b = [[0, 10, 0, 0.85, np.pi], [10, 0, 0, 0.85, np.pi]]
    apart = [[0, 0, 5, 0.85, 0], [10, 10, 5, 0.85, 0]]
    assert find_robot_contacts([("rover1", "rover", a), ("rover2", "rover", b)], CONFIG)
    assert not find_robot_contacts([("rover1", "rover", a), ("rover2", "rover", apart)], CONFIG)


def test_every_actuator_accelerates_and_brakes():
    from pipeline.motion import keyframes, move_time
    assert move_time(10, 1.0, 0.5) == 12.0                  # 10 s of travel plus 2 s of ramps
    assert np.isclose(move_time(1.0, 1.0, 0.5), 2 * np.sqrt(2))
    frames = keyframes(10, 1.0, 0.5, 0.5)
    times, distance = np.array(frames).T
    assert np.all(np.diff(times) > 0) and np.isclose(times[-1], 12.0) and np.isclose(distance[-1], 10)


def test_localiser_recovers_a_drifted_pose_from_the_hangar_map(tmp_path):
    from pipeline.localisation import Localiser, yaw_matrix
    from pipeline.mapping import HangarMap
    path = tmp_path / "block.stl"
    trimesh.creation.box((3, 3, 2)).export(path)
    world = World(ROOT / "assets/Hangar_model.stl", path, 1, CONFIG)
    hangar = HangarMap(trimesh.load_mesh(ROOT / "assets/Hangar_model.stl", process=False))
    position, yaw, mount = np.array([-20.0, 10.0]), 0.4, np.array([0.44, 0.0, 0.45])
    origin = np.array([*position, 0.0]) + yaw_matrix(yaw) @ mount
    sweep = world.lidar_scan(origin, yaw_matrix(yaw), CONFIG["rover_lidar"])
    localiser = Localiser(hangar, position + [0.15, -0.1], yaw + 0.02)
    assert localiser.correct(sweep, mount)
    assert np.linalg.norm(localiser.position - position) < 0.02 and abs(localiser.yaw - yaw) < 0.002


def test_merge_prefers_the_point_taken_from_closer(tmp_path):
    from pipeline.merge import RangeRankedCloud
    cloud = RangeRankedCloud(0.5, workdir=tmp_path)
    far, near = np.array([[1.1, 1.1, 1.1]]), np.array([[1.2, 1.2, 1.2]])
    cloud.add(far, [1.1, 1.1, 31.1])
    cloud.add(near, [1.2, 1.2, 3.2])
    cloud.write_ply(tmp_path / "out.ply")
    assert cloud.count == 1 and np.allclose(cloud.sample(10), near)


def test_every_roof_column_is_a_length_the_product_adjusts_to():
    hangar = ROOT / "assets/Hangar_model.stl"
    world = World.__new__(World)
    from simulation.world import ray_scene
    from pipeline.mesh_utils import split_long_triangles
    world._hangar_scene = ray_scene(split_long_triangles(trimesh.load_mesh(hangar, process=False), 1.0))
    mount = CONFIG["overhead_mount"]
    low, high = mount["column_length_range_m"]
    for position in CONFIG["overhead_scanner"]["positions_m"]:
        drop = (world.roof_above(position) - mount["clamp_height_m"]
                - position[2] - mount["plate_top_above_centre_m"])
        assert low <= drop <= high


def test_rover_energy_matches_published_runtimes_and_adds_loads():
    from run_mission import rover_energy_wh
    rover = CONFIG["rover"]
    bare = dict(rover, computer_w=0, lidar_w=0, lift_moving_w=0, lift_idle_w=0)
    hours = rover["average_runtime_h"] * 3600
    drive = hours * rover["average_drive_fraction"]
    assert np.isclose(rover_energy_wh(bare, hours, drive, 0), rover["battery_wh"])
    assert np.isclose(rover_energy_wh(bare, rover["standby_runtime_h"] * 3600, 0, 0), rover["battery_wh"])
    assert rover_energy_wh(rover, 3600, 600, 60) > rover_energy_wh(bare, 3600, 600, 60)


def test_urdf_files_match_the_configured_robot():
    from replay.build import MODELS, URDF, read_urdf
    rover, cfg = read_urdf(URDF / "husky_a300_scan_rover.urdf"), CONFIG["rover"]
    parents = {j["child"]: j for j in rover["joints"]}

    def height(link, lift):
        z = 0.0
        while link in parents:
            joint = parents[link]
            z += joint["xyz"][2] + (lift if joint["type"] == "prismatic" else 0.0)
            link = joint["parent"]
        return z

    stage = (cfg["scanner_height_m"] - cfg["scanner_low_m"]) / 2
    assert np.isclose(height("faro_focus_premium_head", 0.0), cfg["scanner_low_m"])
    assert np.isclose(height("faro_focus_premium_head", stage), cfg["scanner_height_m"])
    for urdf in (rover, read_urdf(URDF / "faro_focus_roof_scanner.urdf")):
        for visuals in urdf["links"].values():
            for visual in visuals:
                folder = next(d.name for d in MODELS.iterdir() if visual["model"].startswith(d.name + "_"))
                assert (MODELS / folder / (visual["model"][len(folder) + 1:] + ".stl")).is_file()
