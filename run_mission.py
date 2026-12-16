"""Autonomous mission: find the object, scan it, write one stitched PLY.

    python run_mission.py --object assets/b787_10.stl --output output/scan.ply

The object STL goes straight to the simulator (simulation/world.py). Everything
else here works from sensor returns, the hangar map and the target survey.
"""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import trimesh
import yaml

from pipeline.localisation import Localiser, yaw_matrix
from pipeline.mapping import HangarMap, SurfaceMap, remove_isolated
from pipeline.merge import TiledCloud
from pipeline.motion import move_time, keyframes
from pipeline.navigation import FloorGrid, HeightMap, clear_line, distances_from, shortcut, trace
from pipeline.planner import Planner, lattice
from pipeline.resection import resect
from simulation.robot_contacts import find_robot_contacts
from simulation.plant import Plant
from simulation.world import World

ROOT = Path(__file__).resolve().parent


def look_at_rotation(position, target):
    """Sensor-to-world rotation of a fixed lidar: +X forward, +Z roughly up."""
    forward = np.asarray(target, float) - position
    forward /= np.linalg.norm(forward)
    left = np.cross([0.0, 0.0, 1.0], forward)
    left /= np.linalg.norm(left)
    return np.column_stack((forward, left, np.cross(forward, left)))


class Agent:
    def __init__(self, kind, index, position):
        self.kind, self.index = kind, index
        self.name = f"{kind}{index + 1}"
        self.position = np.array(position, float)   # scanner optical centre, as the system believes it
        self.yaw = 0.0
        self.time = 0.0
        self.drive_time = 0.0
        self.scan_time = 0.0
        self.distance = 0.0
        self.scans = 0
        self.active = True
        self.nav = None                              # rover localiser
        self.track = []                              # replay keyframes

    def key(self):
        self.track.append([round(float(self.time), 2), *np.round(self.position, 3).tolist(),
                           round(float(self.yaw), 3)])


class Mission:
    def __init__(self, args):
        self.args = args
        self.cfg = yaml.safe_load(Path(args.config).read_text())
        if args.rovers is not None:
            self.cfg["rover"]["count"] = args.rovers
        self.rng = np.random.default_rng(args.seed + 2)
        hangar = trimesh.load_mesh(args.hangar, process=False)
        self.map = HangarMap(hangar)
        self.world = World(args.hangar, args.object, args.seed, self.cfg)
        self.survey = self.world.surveyed_targets()
        Path(args.output).parent.mkdir(parents=True, exist_ok=True)
        self.cloud = TiledCloud(voxel=args.voxel, workdir=Path(args.output).parent)
        rover = self.cfg["rover"]
        radius = (np.hypot(rover["length_m"] / 2 + rover["chassis_offset_m"], rover["width_m"] / 2)
                  + rover["clearance_m"])
        # Rovers drive with the lift lowered; the second grid says where it may be raised.
        self.grid = FloorGrid(self.map.bounds, self.map.obstacles, radius, rover["scanner_low_m"] + 0.35)
        self.tall = FloorGrid(self.map.bounds, self.map.obstacles, radius, rover["scanner_height_m"] + 0.45)
        self.height = HeightMap(self.map.bounds)
        self.plant = Plant(self.world, self.cfg, args.seed)
        self.stations, self.log_lines, self.plans = [], [], []
        self.reported = 0

    def log(self, message):
        self.log_lines.append(message)
        print(message, flush=True)

    # ---- registration -----------------------------------------------------
    def pose_from_targets(self, name):
        ids, measured = self.plant.observe_targets(name)
        return resect(ids, measured, self.survey)

    def report_contacts(self):
        """Contacts the simulator has detected since the last call."""
        for c in self.plant.collisions[self.reported:]:
            self.log(f"COLLISION {c['robot']} {c['part']} with {c['with']} at t={c['time_s']:.0f}s {c['position_m']}")
        self.reported = len(self.plant.collisions)

    # ---- phase 1: find the object -----------------------------------------
    def discover(self, cranes):
        found = []
        spec = self.cfg["fixed_lidar"]
        for position in spec["positions_m"]:
            position = np.array(position, float)
            rotation = look_at_rotation(position, [0, 0, 0])
            pose = resect(*self.world.observe_targets(position, rotation), self.survey)
            if pose is None:
                continue
            local = self.world.lidar_scan(position, rotation, spec, frames=5)
            points = self.map.foreground(local @ pose[1].T + pose[0], 0.10)
            found.append(remove_isolated(points, 1.0))
        os1_points = np.vstack(found) if found else np.empty((0, 3))
        self.log(f"Fixed lidar: {len(os1_points):,} returns not explained by the hangar")

        # Coarse laser sweep from above: catches small or flat parts the OS1s miss.
        survey_points, views = [], []
        xl, yl = self.cfg["crane"]["x_limits_m"], self.cfg["crane"]["y_limits_m"]
        z = self.cfg["crane"]["retracted_scanner_z_m"]
        plan = [(0, -18), (1, 18)]
        for bridge, x in plan:
            for y in (yl[0] / 2, yl[1] / 2):
                crane = cranes[bridge]
                duration = self.move_crane(crane, np.array([x, y, z]))
                self.plant.park(crane.name)
                pose = self.pose_from_targets(crane.name)
                scan_s = self.planner_time(16, 1.0)
                crane.time += scan_s
                crane.scan_time += scan_s
                crane.scans += 1
                crane.key()
                self.plant.mark(crane.name, crane.time)
                if pose is None:
                    continue
                for local in self.plant.laser_scan(crane.name, 16, keep_background=True):
                    points = self.map.foreground(local @ pose[1].T + pose[0], 0.04, 0.015)
                    survey_points.append(points)
                    views.append(pose[0])
                self.stations.append(self.record(crane, pose, 16, duration, scan_s, "survey"))
        return os1_points, survey_points, views

    def planner_time(self, divisor, fraction):
        return Planner.scan_time(type("T", (), {"cfg": self.cfg["scanner"]})(), divisor, fraction)

    def record(self, agent, pose, divisor, travel_s, scan_s, phase):
        return {"agent": agent.name, "phase": phase, "start_s": round(agent.time - scan_s, 1),
                "travel_s": round(travel_s, 1), "scan_s": round(scan_s, 1),
                "resolution_divisor": divisor,
                "estimated_position_m": np.round(pose[0], 4).tolist(),
                "target_fit_rms_mm": round(pose[2] * 1000, 3), "targets_used": pose[3]}

    # ---- motion -----------------------------------------------------------
    def move_crane(self, crane, goal):
        cfg = self.cfg["crane"]
        top = cfg["retracted_scanner_z_m"]
        start = crane.position.copy()
        legs = [start, np.array([start[0], start[1], top]), np.array([goal[0], goal[1], top]), goal]
        if np.linalg.norm(goal - start) < 0.01:
            return 0.0
        self.plans.append({"agent": crane.name, "t": round(float(crane.time), 1),
                           "p": [np.round(p, 2).tolist() for p in legs]})
        began = crane.time
        duration = self.plant.move_crane(crane.name, goal, began)
        for leg in legs[1:]:
            delta = np.abs(leg - crane.position)
            if delta[2] > 1e-6:
                crane.time += move_time(delta[2], cfg["mast_speed_mps"], cfg["mast_accel_mps2"])
            else:
                crane.time += move_time(delta[:2].max(), cfg["bridge_speed_mps"], cfg["bridge_accel_mps2"])
            crane.distance += float(np.linalg.norm(delta))
            crane.position = leg.copy()
            crane.key()
        assert abs(crane.time - began - duration) < 0.1
        crane.drive_time += duration
        self.report_contacts()
        return duration

    def sense_from_rover(self, rover):
        """One OS1 sweep: correct the rover's pose estimate, then add newly seen obstacles."""
        cfg, spec = self.cfg["rover"], self.cfg["rover_lidar"]
        local = self.plant.lidar(rover.name)
        mount = np.array(cfg["lidar_mount_m"], float)
        rover.nav.correct(local, mount)
        rover.position[:2], rover.yaw = rover.nav.position, rover.nav.yaw
        near = local[np.linalg.norm(local, axis=1) < spec["obstacle_range_m"]]
        rotation = yaw_matrix(rover.yaw)
        origin = np.array([*rover.position[:2], 0.0]) + rotation @ mount
        points = self.map.foreground(near @ rotation.T + origin, 0.12)
        points = remove_isolated(points, 0.5)
        self.grid.add(points)
        self.tall.add(points)
        self.height.add(points)

    def lift(self, rover, z):
        """Raise or lower the rover's scanner."""
        if abs(rover.position[2] - z) < 0.01:
            return
        rover.key()
        rover.time += self.plant.lift(rover.name, z, rover.time)
        rover.position[2] = z
        rover.key()
        self.report_contacts()

    def reserved(self, mover, agents):
        """Floor positions other robots occupy from the mover's current time onwards."""
        points = []
        for other in agents:
            if other is mover or not other.track:
                continue
            k = np.asarray(other.track, float)
            since = mover.time - 2.0
            times = np.concatenate([[since], k[k[:, 0] > since, 0]])
            path = np.stack([np.interp(times, k[:, 0], k[:, i]) for i in (1, 2, 3)], 1)
            for a, b in zip(path[:-1], path[1:]):
                steps = max(int(np.linalg.norm(b[:2] - a[:2]) / 0.3), 1)
                points.extend(a + (b - a) * np.linspace(0, 1, steps + 1)[:, None])
            points.append(path[-1])
        points = np.array(points)
        if not len(points):
            return []
        low = points[:, 2] < 2.4       # rovers, and crane heads lowered to rover height
        return np.unique(np.round(points[low, :2], 1), axis=0)

    def drive(self, rover, goal_cell, others):
        """Turn-and-go along straight legs, localising and sensing on the way."""
        cfg = self.cfg["rover"]
        began = rover.time
        goal = self.grid.centre(goal_cell)
        for _ in range(12):
            self.sense_from_rover(rover)
            blocked = self.grid.blocked(others)
            start = self.grid.index(rover.position[:2])
            blocked[start[0], start[1]] = False
            if blocked[goal_cell[0], goal_cell[1]]:
                break
            dist, parent = distances_from(blocked, start)
            if not np.isfinite(dist[goal_cell[0], goal_cell[1]]):
                break
            cells = [self.grid.centre(c) for c in trace(parent, blocked.shape, goal_cell)]
            path = shortcut(blocked, self.grid.origin, [rover.position[:2].copy(), *cells[1:]])
            self.plans.append({"agent": rover.name, "t": round(float(rover.time), 1),
                               "p": [np.round([*p, 0.05], 2).tolist() for p in path]})
            if not self.follow(rover, path[1:], others):
                continue                     # something new in the way: plan again
            self.sense_from_rover(rover)
            rover.key()
            rover.drive_time += rover.time - began
            return np.linalg.norm(rover.position[:2] - goal) < 0.6
        rover.drive_time += rover.time - began
        return False

    def follow(self, rover, vertices, others):
        cfg = self.cfg["rover"]
        for vertex in vertices:
            delta = vertex - rover.position[:2]
            length = float(np.linalg.norm(delta))
            if length < 0.05:
                continue
            heading = float(np.arctan2(delta[1], delta[0]))
            angle = (heading - rover.yaw + np.pi) % (2 * np.pi) - np.pi
            rover.key()
            rover.nav.turn(self.plant.turn(rover.name, angle, rover.time))
            rover.time += move_time(angle, cfg["turn_rate_radps"], cfg["turn_accel_radps2"])
            rover.yaw = rover.nav.yaw
            rover.key()
            # one continuous trapezoidal leg, localising about every 2 m
            profile = keyframes(length, cfg["speed_mps"], cfg["accel_mps2"], 0.25)
            done, t0 = 0, 0.0
            while done < len(profile):
                upto = done + 1
                while upto < len(profile) and profile[upto - 1][1] - (profile[done - 1][1] if done else 0) < 2.0:
                    upto += 1
                s0 = profile[done - 1][1] if done else 0.0
                chunk = [(t - t0, s - s0) for t, s in profile[done:upto]]
                odometry, gyro = self.plant.drive(rover.name, chunk, rover.time)
                rover.nav.drive(odometry)
                rover.nav.turn(gyro)
                rover.time += chunk[-1][0]
                rover.distance += odometry
                t0, done = profile[upto - 1][0], upto
                self.sense_from_rover(rover)
                rover.key()
                self.report_contacts()
                if done < len(profile):
                    remaining = vertex - rover.position[:2]
                    ahead = rover.position[:2] + remaining * min(1.0, 3.5 / max(np.linalg.norm(remaining), 1e-6))
                    fresh = self.grid.blocked(others)
                    here = self.grid.index(rover.position[:2])
                    fresh[max(here[0] - 1, 0):here[0] + 2, max(here[1] - 1, 0):here[1] + 2] = False
                    if not clear_line(fresh, self.grid.origin, rover.position[:2], ahead):
                        rover.time += cfg["speed_mps"] / cfg["accel_mps2"]     # brake to a stop
                        return False
                    # steer back onto the leg if odometry or slip pulled the rover off it
                    steer = float(np.arctan2(remaining[1], remaining[0]))
                    correction = (steer - rover.yaw + np.pi) % (2 * np.pi) - np.pi
                    if 0.01 < abs(correction) < 0.3:
                        rover.nav.turn(self.plant.steer(rover.name, correction))
                        rover.yaw = rover.nav.yaw
        return True

    # ---- phase 2: scan ----------------------------------------------------
    def candidates(self, planner):
        pts = planner.surface.points
        low, high = pts[:, :2].min(0), pts[:, :2].max(0)
        diag = float(np.linalg.norm(pts.max(0) - pts.min(0)))
        margin = float(np.clip(0.12 * diag, 1.6, 6.0))
        spacing = float(np.clip(diag / 28, 0.6, 3.2))
        bounds = self.map.bounds
        floor = lattice(np.maximum(low - margin, bounds[0, :2] + 1), np.minimum(high + margin, bounds[1, :2] - 1), spacing)
        if diag < 8:     # small part: add rings at close stand-off
            centre = (low + high) / 2
            radius = float(np.linalg.norm(high - low) / 2)
            angles = np.linspace(0, 2 * np.pi, 12, endpoint=False)
            rings = [centre + (radius + r) * np.stack([np.cos(angles), np.sin(angles)], 1) for r in (1.1, 1.8, 2.8)]
            floor = np.vstack([floor, *rings])
        crane_cfg = self.cfg["crane"]
        over = lattice(low - margin, high + margin, spacing * 1.4)
        if diag < 8:
            over = np.vstack([over, floor[::3], (low + high)[None] / 2])
        over = over[(over[:, 0] >= crane_cfg["x_limits_m"][0]) & (over[:, 0] <= crane_cfg["x_limits_m"][1])
                    & (over[:, 1] >= crane_cfg["y_limits_m"][0]) & (over[:, 1] <= crane_cfg["y_limits_m"][1])]
        high_points = []
        for xy in over:
            top = self.height.under(xy, crane_cfg["mast_radius_m"] + 0.6)
            floor_z = max(crane_cfg["lowest_scanner_z_m"], top + 0.9)
            for extra in (0.0, 2.5, 7.0):
                z = min(floor_z + extra, crane_cfg["retracted_scanner_z_m"])
                if z >= floor_z - 1e-6:
                    high_points.append((round(float(xy[0]), 2), round(float(xy[1]), 2), round(float(z), 1)))
        return floor, np.array(sorted(set(high_points)))

    def exploration_points(self, surface):
        """A sparse set of floor stations so that hidden undersides get observed."""
        pts = surface.points
        low, high = pts[:, :2].min(0), pts[:, :2].max(0)
        diag = float(np.linalg.norm(high - low))
        if diag < 8:
            centre = (low + high) / 2
            angles = np.linspace(0, 2 * np.pi, 4, endpoint=False)
            return centre + (diag / 2 + 1.6) * np.stack([np.cos(angles), np.sin(angles)], 1)
        spacing = float(np.clip(diag / 6, 6, 16))
        return lattice(low + spacing * 0.3, high - spacing * 0.3, spacing)

    def run(self):
        started = time.perf_counter()
        cfg = self.cfg
        cranes = [Agent("crane", i, (x, 0.0, cfg["crane"]["retracted_scanner_z_m"]))
                  for i, x in enumerate((-34.0, 34.0))]
        rovers = [Agent("rover", i, (*cfg["rover"]["home_m"][i], cfg["rover"]["scanner_low_m"]))
                  for i in range(cfg["rover"]["count"])]
        for agent in cranes + rovers:
            agent.key()
        for crane in cranes:
            self.plant.add_crane(crane.name, crane.position)
        for rover in rovers:       # parked at surveyed home docks, facing the middle
            rover.yaw = float(np.arctan2(-rover.position[1], -rover.position[0]))
            rover.nav = Localiser(self.map, rover.position, rover.yaw)
            self.plant.add_rover(rover.name, rover.position, rover.yaw)

        os1_points, survey_points, _ = self.discover(cranes)
        seen = np.vstack([p for p in survey_points if len(p)]) if any(len(p) for p in survey_points) else os1_points
        if len(seen) < 20:
            raise RuntimeError("No object was found in the work volume.")
        coarse = remove_isolated(seen[::max(1, len(seen) // 600_000)], 0.6)
        os1_points = remove_isolated(os1_points, 0.6)
        for p in survey_points:
            self.cloud.add(p)
        everything = np.vstack([coarse, os1_points])
        extent = float(np.max(np.percentile(everything, 99.9, axis=0) - np.percentile(everything, 0.1, axis=0)))
        surface = SurfaceMap(voxel=float(np.clip(extent / 250, 0.03, 0.25)))
        surface.add(coarse, np.array([0, 0, 18.0]))
        self.grid.add(everything)
        self.tall.add(everything)
        self.height.add(everything)
        discovery_time = max(a.time for a in cranes)
        self.log(f"Object located: extent about {extent:.1f} m, {len(surface.points):,} surface cells, "
                 f"t={discovery_time:.0f}s")
        self.discovery_time = discovery_time
        for rover in rovers:
            rover.time = discovery_time
            rover.key()
            self.plant.mark(rover.name, discovery_time)

        planner = Planner(surface, cfg, seed=self.args.seed)
        explore = list(self.exploration_points(surface))
        floor, overhead = self.candidates(planner)
        used = set()
        map_size = len(surface.points)
        since_refresh = 0
        while len(planner.done) < self.args.max_stations:
            active = [a for a in rovers + cranes if a.active]
            if not active:
                break
            agent = min(active, key=lambda a: a.time)
            choice = self.pick(agent, planner, floor, overhead, explore, used, rovers, cranes)
            if choice is None:
                agent.active = False
                continue
            goal, divisor, gain, phase = choice
            before = agent.time
            self.plant.mark(agent.name, before)          # it was waiting until now
            if agent.kind == "rover":
                others = self.reserved(agent, rovers + cranes)
                cell = self.grid.index(goal[:2])
                self.lift(agent, cfg["rover"]["scanner_low_m"])
                if not self.drive(agent, cell, others):
                    used.add((agent.kind, tuple(np.round(goal, 1))))
                    agent.time += 1.0
                    continue
                self.lift(agent, float(goal[2]))
                self.plant.park(agent.name, agent.position)
            else:
                self.move_crane(agent, goal)
                self.plant.park(agent.name)
            travel = agent.time - before
            used.add((agent.kind, tuple(np.round(goal, 1))))
            pose = self.pose_from_targets(agent.name)
            if pose is None:
                self.log(f"{agent.name}: too few targets visible, station skipped")
                continue
            if agent.kind == "rover":      # the target fix also resets the driving estimate
                agent.nav.reset(pose[0], np.arctan2(pose[1][1, 0], pose[1][0, 0]))
                agent.position[:2], agent.yaw = agent.nav.position, agent.nav.yaw
            scan_s, window = planner.station_time(pose[0], divisor)
            agent.time += scan_s
            agent.scan_time += scan_s
            agent.scans += 1
            agent.key()
            self.plant.mark(agent.name, agent.time)
            returns = 0
            fresh = []
            for local in self.plant.laser_scan(agent.name, divisor, window=window):
                points = (local @ pose[1].T.astype(np.float32) + pose[0].astype(np.float32))
                points = points[points[:, 2] > 0.006]
                returns += len(points)
                self.cloud.add(points)
                fresh.append(points[::211].astype(float))
            if fresh:
                fresh = np.vstack(fresh)
                surface.add(fresh, pose[0])
                self.height.add(fresh)
                self.grid.add(fresh)
                self.tall.add(fresh)
            planner.commit(pose[0], divisor)
            station = self.record(agent, pose, divisor, travel, scan_s, phase)
            station["returns"] = returns
            self.stations.append(station)
            since_refresh += 1
            grown = len(surface.points) - map_size
            if grown > 0.04 * map_size or (since_refresh >= 8 and grown > 0):
                planner.refresh()
                map_size, since_refresh = len(surface.points), 0
                floor, overhead = self.candidates(planner)
            self.log(f"[{len(planner.done):3d}] {agent.name:7s} t={agent.time:6.0f}s 1/{divisor} "
                     f"returns={returns/1e6:5.1f}M fit={pose[2]*1000:.2f}mm "
                     f"est.coverage={100*planner.covered_estimate():.1f}%")
        planner.refresh()
        return self.finish(rovers, cranes, planner, discovery_time, extent, started)

    def pick(self, agent, planner, floor, overhead, explore, used, rovers, cranes):
        cfg = self.cfg
        if agent.kind == "rover":
            others = self.reserved(agent, rovers + cranes)
            blocked = self.grid.blocked(others)
            start = self.grid.index(agent.position[:2])
            blocked[start[0], start[1]] = False
            dist, _ = distances_from(blocked, start)
            reach = lambda xy: dist[tuple(self.grid.index(xy))]
            tall = self.tall.blocked(others)

            def heights(xy):
                yield cfg["rover"]["scanner_low_m"]
                if not tall[tuple(self.grid.index(xy))]:
                    yield cfg["rover"]["scanner_height_m"]

            while explore:
                order = np.argsort([reach(xy) for xy in explore])
                xy = explore.pop(int(order[0]))
                # nearest free cell to the requested exploration point
                offsets = lattice((-2, -2), (2, 2), 0.5)
                for off in offsets[np.argsort(np.linalg.norm(offsets, axis=1))]:
                    if np.isfinite(reach(xy + off)):
                        scored = [(planner.evaluate(np.array([*(xy + off), z])), z) for z in heights(xy + off)]
                        (gain, divisor), z = max(scored)
                        return np.array([*(xy + off), z]), max(divisor, 4), gain, "explore"
            options = [(np.array([*xy, z]), reach(xy) / cfg["rover"]["speed_mps"])
                       for xy in floor if np.isfinite(reach(xy)) for z in heights(xy)]
        else:
            other = cranes[1 - agent.index]
            gap = cfg["crane"]["min_bridge_gap_m"]
            options = []
            track = np.asarray(other.track, float)
            later = track[track[:, 0] > agent.time - 2.0, 1]
            xs = np.append(later, [np.interp(agent.time, track[:, 0], track[:, 1]), other.position[0]])
            floor_taken = self.reserved(agent, rovers)
            for goal in overhead:
                if agent.index == 0 and goal[0] > xs.min() - gap:
                    continue
                if agent.index == 1 and goal[0] < xs.max() + gap:
                    continue
                if goal[2] < 2.4 and len(floor_taken) and np.min(np.linalg.norm(floor_taken - goal[:2], axis=1)) < 1.6:
                    continue
                if goal[2] < self.height.under(goal[:2], cfg["crane"]["mast_radius_m"] + 0.5) + 0.7:
                    continue
                c = cfg["crane"]
                d = np.abs(goal - agent.position)
                travel = move_time(max(d[0], d[1]), c["bridge_speed_mps"], c["bridge_accel_mps2"])
                for z in (agent.position[2], goal[2]):
                    travel += move_time(c["retracted_scanner_z_m"] - z, c["mast_speed_mps"], c["mast_accel_mps2"])
                options.append((goal, travel))
        options = [o for o in options if (agent.kind, tuple(np.round(o[0], 1))) not in used]
        if not options:
            return None
        # Rank cheaply-reachable candidates first, then score a manageable subset.
        if len(options) > 160:
            times = np.array([o[1] for o in options])
            near = np.argsort(times)[:80]
            rest = np.setdiff1d(np.arange(len(options)), near)
            keep = np.concatenate([near, self.rng.choice(rest, min(80, len(rest)), replace=False)])
            options = [options[i] for i in keep]
        best = None
        for goal, travel in options:
            gain, divisor = planner.evaluate(goal)
            score = gain / (travel + planner.station_time(goal, divisor)[0] + 20.0)
            if gain >= self.args.min_gain and (best is None or score > best[0]):
                best = (score, goal, divisor, gain)
        if best is None:
            return None
        return best[1], best[2], best[3], "coverage"

    # ---- outputs ----------------------------------------------------------
    def finish(self, rovers, cranes, planner, discovery_time, extent, started):
        out = Path(self.args.output)
        out.parent.mkdir(parents=True, exist_ok=True)
        count = self.cloud.write_ply(out)
        agents = rovers + cranes
        makespan = max(a.time for a in agents)
        self.report_contacts()
        robots = self.plant.robots.values()
        for contact in find_robot_contacts([(r.name, r.kind, r.track) for r in robots], self.cfg):
            self.plant.collisions.append(contact)
        self.report_contacts()
        rover_cfg, scanner = self.cfg["rover"], self.cfg["scanner"]
        batteries = {}
        for a in agents:
            entry = {"scanner_battery_used_fraction": round(a.time / 3600 / scanner["battery_hours"], 3),
                     "scanner_battery_swaps": int(a.time // (scanner["battery_hours"] * 3600))}
            if a.kind == "rover":
                entry["rover_battery_used_fraction"] = round(a.time / 3600 / rover_cfg["battery_hours"], 3)
            batteries[a.name] = entry
        fits = [s["target_fit_rms_mm"] for s in self.stations]
        report = {
            "seed": self.args.seed,
            "total_mission_time_s": round(makespan, 1),
            "total_mission_time_min": round(makespan / 60, 1),
            "discovery_time_s": round(discovery_time, 1),
            "station_count": len(self.stations),
            "object_extent_estimate_m": round(extent, 2),
            "point_count": count,
            "point_spacing_voxel_m": self.args.voxel,
            "planner_coverage_estimate_of_observed_surface_percent": round(100 * planner.covered_estimate(), 1),
            "planner_note": "Self-estimate from the pipeline's own map; NOT the judges' 3 mm score.",
            "target_fit_rms_mm_median": round(float(np.median(fits)), 3) if fits else None,
            "perception_sensor_count": self.cfg["fixed_lidar"]["count"] + 2 * len(rovers) + len(cranes),
            "collisions": self.plant.collisions,
            "navigation_error_at_stops_m": {       # simulator-side check of the drive-time localiser
                "median": round(float(np.median(self.plant.errors)), 3) if self.plant.errors else None,
                "max": round(float(np.max(self.plant.errors)), 3) if self.plant.errors else None},
            "batteries": batteries,
            "agents": {a.name: {"scans": a.scans, "distance_m": round(a.distance, 1),
                                "drive_s": round(a.drive_time, 1), "scan_s": round(a.scan_time, 1),
                                "finished_s": round(a.time, 1)} for a in agents},
            "stations": self.stations,
            "compute_wallclock_s": round(time.perf_counter() - started, 1),
        }
        (out.parent / "run_report.json").write_text(json.dumps(report, indent=2))
        (out.parent / "mission.log").write_text("\n".join(self.log_lines) + "\n")
        if not self.args.no_replay:
            from replay.build import build_replay
            build_replay(out.parent / "replay.html", self, agents, self.cloud.sample(60_000))
        self.cloud.close()
        self.log(f"Done: {count:,} points, {len(self.stations)} stations, mission {makespan/60:.1f} min, "
                 f"{len(self.plant.collisions)} collisions, compute {report['compute_wallclock_s']:.0f}s")
        return report


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hangar", default=str(ROOT / "assets/Hangar_model.stl"))
    ap.add_argument("--object", required=True, help="Read by the simulator only")
    ap.add_argument("--config", default=str(ROOT / "config/system.yaml"))
    ap.add_argument("--output", default="output/scan.ply")
    ap.add_argument("--seed", type=int, default=42, help="Object placement and noise")
    ap.add_argument("--voxel", type=float, default=0.004, help="Merged point spacing (m)")
    ap.add_argument("--max-stations", type=int, default=140)
    ap.add_argument("--min-gain", type=float, default=0.0025,
                    help="Stop when a station would add less than this fraction of the surface")
    ap.add_argument("--rovers", type=int)
    ap.add_argument("--no-replay", action="store_true")
    return ap.parse_args(argv)


if __name__ == "__main__":
    Mission(parse()).run()
