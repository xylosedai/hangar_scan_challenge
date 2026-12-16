"""Truth side of the robots: where each one physically is, and what touches what.

The mission software sends motion commands and gets back what real hardware
would report (odometry, gyro, sensor returns). True poses never leave this
module except to draw the replay and to score the run.
"""

import numpy as np

from pipeline.motion import keyframes
from simulation.robots import RoverBody, CraneBody


def yaw_matrix(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def small_tilt(rng, sigma):
    a, b = rng.normal(0, sigma, 2)
    rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    return rx @ ry


class _Robot:
    def __init__(self, name, kind, position, yaw):
        self.name, self.kind = name, kind
        self.position = np.array(position, float)     # true scanner position
        self.commanded = self.position.copy()
        self.yaw = float(yaw)
        self.rotation = None                          # true scanner orientation at a stop
        self.station = self.position.copy()
        self.track = []

    def key(self, t):
        self.track.append([round(float(t), 2), *np.round(self.position, 3).tolist(), round(float(self.yaw), 4)])


class Plant:
    def __init__(self, world, config, seed):
        self.world, self.cfg = world, config
        self.rng = np.random.default_rng(seed + 2)
        self.robots = {}
        self.collisions = []
        self.errors = []               # navigation error at each stop, for the report only
        self.rover_body, self.crane_body = RoverBody(config), CraneBody(config)
        self.extrinsic = {}            # lidar mounting error per rover (x, y, yaw)

    def add_rover(self, name, position, yaw):
        position = np.array(position, float) + [*self.rng.normal(0, 0.02, 2), 0.0]
        self.robots[name] = _Robot(name, "rover", position, yaw + self.rng.normal(0, 0.01))
        cfg = self.cfg["rover"]
        self.extrinsic[name] = (*self.rng.normal(0, cfg["lidar_mount_error_m"], 2),
                                self.rng.normal(0, np.radians(cfg["lidar_mount_error_deg"])))
        self.robots[name].key(0.0)

    def add_crane(self, name, position):
        self.robots[name] = _Robot(name, "crane", position, 0.0)
        self.robots[name].key(0.0)

    def mark(self, name, t):
        """Note that the robot was still here at time t."""
        self.robots[name].key(t)

    # ---- collisions -------------------------------------------------------
    def check(self, name, t):
        robot = self.robots[name]
        body = self.rover_body if robot.kind == "rover" else self.crane_body
        parts = (body.parts(robot.position[:2], robot.yaw, robot.position[2]) if robot.kind == "rover"
                 else body.parts(robot.position))
        for part, points in parts.items():
            for label, hits in zip(("object", "hangar"), self.world.contact(points, 0.01)):
                if hits.any() and not any(c["robot"] == name and c["with"] == label and c["part"] == part
                                          and t - c["time_s"] < 20 for c in self.collisions):
                    where = points[np.argmax(hits)]
                    self.collisions.append({"robot": name, "part": part, "with": label, "time_s": round(float(t), 1),
                                            "position_m": np.round(where, 2).tolist()})

    # ---- rover actuators --------------------------------------------------
    def turn(self, name, angle, start):
        """Turn on the spot by a commanded angle. Returns the gyro reading."""
        cfg, robot = self.cfg["rover"], self.robots[name]
        frames = keyframes(abs(angle), cfg["turn_rate_radps"], cfg["turn_accel_radps2"], 0.3)
        if not frames:
            return 0.0
        robot.key(start)
        true = angle + self.rng.normal(0, cfg["gyro_noise_rad"])
        base = robot.yaw
        centre = robot.position[:2].copy()
        for t, s in frames:
            robot.yaw = base + true * s / abs(angle)
            robot.position[:2] = centre
            self.check(name, start + t)
            robot.key(start + t)
        duration = frames[-1][0]
        bias = np.radians(cfg["gyro_bias_dps"]) * duration
        return true + bias + self.rng.normal(0, cfg["gyro_noise_rad"])

    def steer(self, name, angle):
        """Small heading correction made while rolling. Returns the gyro reading."""
        true = angle + self.rng.normal(0, self.cfg["rover"]["gyro_noise_rad"])
        self.robots[name].yaw += true
        return true + self.rng.normal(0, self.cfg["rover"]["gyro_noise_rad"])

    def drive(self, name, frames, start):
        """Drive straight along the heading. `frames` = [(t, distance)] of the commanded profile.

        Returns (odometry distance, gyro heading change).
        """
        cfg, robot = self.cfg["rover"], self.robots[name]
        if not frames:
            return 0.0, 0.0
        robot.key(start + 0.0)
        length = frames[-1][1]
        slip = self.rng.normal(0, cfg["wheel_slip_sigma"])
        drift = self.rng.normal(0, cfg["gyro_noise_rad"])
        origin, yaw, last = robot.position[:2].copy(), robot.yaw, 0.0
        for t, s in frames:
            robot.yaw = yaw + drift * s / length
            robot.position[:2] = robot.position[:2] + (s - last) * (1 + slip) * np.array(
                [np.cos(robot.yaw), np.sin(robot.yaw)])
            last = s
            self.check(name, start + t)
            robot.key(start + t)
        odometry = length * (1 + self.rng.normal(0, 0.002))
        gyro = drift + np.radians(cfg["gyro_bias_dps"]) * frames[-1][0] + self.rng.normal(0, cfg["gyro_noise_rad"])
        return odometry, gyro

    def lift(self, name, z, start):
        """Move the lift column; returns the duration."""
        cfg, robot = self.cfg["rover"], self.robots[name]
        frames = keyframes(abs(robot.position[2] - z), cfg["lift_speed_mps"], cfg["lift_accel_mps2"], 0.1)
        if not frames:
            return 0.0
        robot.key(start)
        base, sign = robot.position[2], np.sign(z - robot.position[2])
        for t, s in frames:
            robot.position[2] = base + sign * s
            self.check(name, start + t)
            robot.key(start + t)
        return frames[-1][0]

    def lidar(self, name):
        """One OS1 sweep from the rover's front mount, in the sensor frame."""
        cfg, spec, robot = self.cfg["rover"], self.cfg["rover_lidar"], self.robots[name]
        dx, dy, dyaw = self.extrinsic[name]          # unknown to the pipeline
        mount = np.array(cfg["lidar_mount_m"], float) + [dx, dy, 0.0]
        origin = np.array([robot.position[0], robot.position[1], 0.0]) + yaw_matrix(robot.yaw) @ mount
        return self.world.lidar_scan(origin, yaw_matrix(robot.yaw + dyaw), spec,
                                     blind_rear_deg=cfg["lidar_blind_rear_deg"])

    # ---- crane actuators --------------------------------------------------
    def move_crane(self, name, goal, start):
        """Retract, travel, descend. Returns the duration."""
        cfg, robot = self.cfg["crane"], self.robots[name]
        here, goal = robot.commanded, np.array(goal, float)
        if np.linalg.norm(goal - here) < 0.01:
            return 0.0
        top = cfg["retracted_scanner_z_m"]
        legs = [np.array([here[0], here[1], top]), np.array([goal[0], goal[1], top]), goal]
        t = start
        robot.position = here.copy()                 # stop error does not accumulate (absolute encoders)
        robot.key(t)
        for leg in legs:
            origin = robot.position.copy()
            delta = leg - origin
            length = float(np.linalg.norm(delta))
            if length < 1e-6:
                continue
            if abs(delta[2]) > 1e-6:
                speed, accel = cfg["mast_speed_mps"], cfg["mast_accel_mps2"]
                drive_length = abs(delta[2])
            else:       # bridge and trolley together; the longer axis sets the time
                speed, accel = cfg["bridge_speed_mps"], cfg["bridge_accel_mps2"]
                drive_length = float(max(abs(delta[0]), abs(delta[1])))
            frames = keyframes(drive_length, speed, accel, 0.4)
            for dt, s in frames:
                robot.position = origin + delta * s / drive_length
                self.check(name, t + dt)
                robot.key(t + dt)
            t += frames[-1][0]
        robot.commanded = goal.copy()
        return t - start

    # ---- stops and the scanner --------------------------------------------
    def park(self, name, estimate=None):
        """The robot is stationary: fix the true scanner pose for this stop."""
        robot = self.robots[name]
        if robot.kind == "rover":
            robot.station = robot.position + [0, 0, self.rng.normal(0, 0.003)]
            robot.rotation = yaw_matrix(robot.yaw) @ small_tilt(self.rng, 0.004)
            if estimate is not None:
                self.errors.append(float(np.linalg.norm(robot.position[:2] - estimate[:2])))
        else:
            robot.position = robot.commanded + self.rng.normal(0, self.cfg["crane"]["stop_pose_sigma_m"], 3)
            robot.station = robot.position.copy()
            robot.rotation = yaw_matrix(self.rng.normal(0, 0.003)) @ np.diag([1.0, -1.0, -1.0])

    def observe_targets(self, name):
        robot = self.robots[name]
        return self.world.observe_targets(robot.station, robot.rotation)

    def laser_scan(self, name, divisor, **options):
        robot = self.robots[name]
        return self.world.laser_scan(robot.station, robot.rotation, divisor, **options)
