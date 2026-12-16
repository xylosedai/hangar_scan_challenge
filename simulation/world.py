"""Truth side of the simulation: the only module that holds the object mesh.

Everything handed back to the pipeline is what a real sensor would report:
points in the sensor's own frame and target observations. The pipeline never
receives the object mesh, its placement, or true sensor poses.
"""

import numpy as np
import open3d as o3d
import trimesh

from pipeline.mesh_utils import split_long_triangles
from simulation.staging import stage_object_on_hangar_floor


def ray_scene(mesh):
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(
        o3d.core.Tensor(np.asarray(mesh.vertices, np.float32)),
        o3d.core.Tensor(np.asarray(mesh.faces, np.uint32)),
    )
    return scene


def cast(scene, origin, directions):
    rays = np.empty((len(directions), 6), np.float32)
    rays[:, :3] = origin
    rays[:, 3:] = directions
    hit = scene.cast_rays(o3d.core.Tensor(rays))
    return hit["t_hit"].numpy(), hit["primitive_normals"].numpy()


def spherical(az, el):
    c = np.cos(el)
    return np.stack([c * np.cos(az), c * np.sin(az), np.sin(el)], axis=-1).astype(np.float32)


class World:
    def __init__(self, hangar_path, object_path, seed, config):
        self.cfg = config
        self.rng = np.random.default_rng(seed + 1)
        hangar = trimesh.load_mesh(hangar_path, process=False)
        obj = trimesh.load_mesh(object_path, process=False)
        for name, mesh in (("hangar", hangar), ("object", obj)):
            if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
                raise ValueError(f"The {name} STL is not a non-empty triangle mesh.")
        obj, _ = stage_object_on_hangar_floor(obj, hangar, np.random.default_rng(seed))
        self._object, self._hangar = obj, hangar
        self._object_scene = ray_scene(split_long_triangles(obj, 1.0))
        self._hangar_scene = ray_scene(split_long_triangles(hangar))
        self.targets_true = self._place_targets()

    # ---- hangar installation ---------------------------------------------
    def _place_targets(self):
        cfg = self.cfg["targets"]
        lo, hi = self._hangar.bounds[:, :2]
        points = []
        inset = 0.9
        for axis, fixed in ((0, lo[1] + inset), (0, hi[1] - inset), (1, lo[0] + inset), (1, hi[0] - inset)):
            for s in np.arange(lo[axis] + 3, hi[axis] - 2, cfg["wall_spacing_m"]):
                for z in cfg["wall_heights_m"]:
                    p = [s, fixed, z] if axis == 0 else [fixed, s, z]
                    points.append(p)
        # mount each one on the first real surface between the hangar interior and the wall
        mounted, scene = [], ray_scene(split_long_triangles(self._hangar))
        for p in np.array(points, float):
            outward = np.array([p[0] - (lo[0] + hi[0]) / 2, p[1] - (lo[1] + hi[1]) / 2, 0.0])
            axis = 0 if min(p[0] - lo[0], hi[0] - p[0]) < min(p[1] - lo[1], hi[1] - p[1]) else 1
            direction = np.zeros(3)
            direction[axis] = np.sign(outward[axis])
            start = p - 5.0 * direction
            t, _ = cast(scene, start, direction[None].astype(np.float32))
            if np.isfinite(t[0]) and t[0] < 7.0:
                mounted.append(start + direction * (t[0] - 0.03))
        return np.array(mounted)

    def surveyed_targets(self):
        """Target coordinates as delivered by the site survey (with survey error)."""
        sigma = self.cfg["targets"]["survey_sigma_m"]
        return self.targets_true + self.rng.normal(0, sigma, self.targets_true.shape)

    def observe_targets(self, position, rotation):
        """Sensor-frame target centres visible from a station."""
        cfg = self.cfg["targets"]
        delta = self.targets_true - position
        dist = np.linalg.norm(delta, axis=1)
        ids = np.flatnonzero((dist < cfg["max_range_m"]) & (dist > 0.6))
        if not len(ids):
            return ids, np.empty((0, 3))
        directions = (delta[ids] / dist[ids, None]).astype(np.float32)
        local = directions @ rotation
        clear = local[:, 2] > -np.sin(np.radians(60))
        for scene in (self._object_scene, self._hangar_scene):
            t, _ = cast(scene, position, directions)
            clear &= t > dist[ids] - 0.05
        ids = ids[clear]
        measured = (self.targets_true[ids] - position) @ rotation
        noise = self.rng.normal(0, cfg["centre_sigma_m"], measured.shape)
        angle = np.radians(self.cfg["scanner"]["angle_sigma_arcsec"] / 3600)
        noise += self.rng.normal(0, angle / np.sqrt(2), measured.shape) * dist[ids, None]
        return ids, measured + noise

    # ---- spinning lidar ----------------------------------------------------
    def lidar_scan(self, position, rotation, spec, frames=1, blind_rear_deg=0.0):
        az = np.linspace(-np.pi, np.pi, spec["columns"], endpoint=False)
        az = az[np.abs(az) <= np.pi - np.radians(blind_rear_deg)]     # own lift column
        half = np.radians(spec["vertical_fov_deg"]) / 2
        el = np.linspace(-half, half, spec["channels"])
        out = []
        for frame in range(frames):
            jitter = self.rng.uniform(0, az[1] - az[0])
            local = spherical(*np.meshgrid(az + jitter, el)).reshape(-1, 3)
            world = local @ rotation.T.astype(np.float32)
            t_obj, _ = cast(self._object_scene, position, world)
            t_han, _ = cast(self._hangar_scene, position, world)
            t = np.minimum(t_obj, t_han)
            ok = (t > spec["min_range_m"]) & (t < spec["max_range_m"])
            r = t[ok] + self.rng.normal(0, spec["range_noise_sigma_m"], ok.sum())
            out.append(local[ok] * r[:, None])
        return np.concatenate(out)

    # ---- terrestrial laser scanner -----------------------------------------
    def laser_scan(self, position, rotation, divisor, keep_background=False, window=None,
                   chunk_cells=8192):
        """Yield sensor-frame points for one stationary scan, in chunks.

        Returns from the hangar are dropped here as a speed-up: a coarse first
        pass finds the angular cells that can contain non-hangar returns and only
        those are sampled at full resolution. (The pipeline would discard hangar
        returns against its map anyway.) Cells are 16 x 16 rays.
        """
        spec = self.cfg["scanner"]
        step = np.radians(spec["full_resolution_step_deg"] * divisor)
        block = 16
        cell = step * block
        n_az = int(np.ceil(2 * np.pi / cell))
        el_low = -np.radians(spec["vertical_fov_deg"] / 2 - 90)
        n_el = int(np.ceil((np.pi / 2 - el_low) / cell))
        rot = rotation.astype(np.float32)

        centres = spherical(
            *np.meshgrid((np.arange(n_az) + 0.5) * cell, el_low + (np.arange(n_el) + 0.5) * cell)
        ).reshape(-1, 3)
        world = centres @ rot.T
        t_obj, _ = cast(self._object_scene, position, world)
        t_han, _ = cast(self._hangar_scene, position, world)
        mask = (t_obj < t_han).reshape(n_el, n_az)
        if keep_background:
            mask[:] = True
        grown = mask.copy()
        for axis in (0, 1):
            for shift in (-1, 1):
                grown |= np.roll(mask, shift, axis=axis)
        if window is not None:       # (world azimuth of the centre, half width)
            azimuth = np.arctan2(world[:, 1], world[:, 0])
            offset = np.angle(np.exp(1j * (azimuth - window[0])))
            grown &= (np.abs(offset) <= window[1]).reshape(n_el, n_az)
        rows, cols = np.nonzero(grown)

        bias = self.rng.uniform(-spec["range_bias_m"], spec["range_bias_m"])
        table = np.array(spec["range_noise_sigma_m"], float)
        angle_sigma = np.radians(spec["angle_sigma_arcsec"] / 3600)
        cos_limit = np.cos(np.radians(spec["max_incidence_deg"]))
        offsets = (np.arange(block) + 0.5) * step
        for start in range(0, len(rows), chunk_cells):
            r = rows[start:start + chunk_cells]
            c = cols[start:start + chunk_cells]
            az = (c[:, None] * cell + offsets[None, :]).astype(np.float32)
            el = (el_low + r[:, None] * cell + offsets[None, :]).astype(np.float32)
            az = np.repeat(az[:, None, :], block, axis=1).ravel()
            el = np.repeat(el[:, :, None], block, axis=2).ravel()
            keep = el <= np.pi / 2
            local = spherical(az[keep], el[keep])
            world = local @ rot.T
            t_obj, normals = cast(self._object_scene, position, world)
            t_han, han_normals = cast(self._hangar_scene, position, world)
            if keep_background:
                nearer = t_han < t_obj
                t_obj = np.where(nearer, t_han, t_obj)
                normals[nearer] = han_normals[nearer]
                ok = (t_obj > spec["min_range_m"]) & (t_obj < 90.0)
            else:
                ok = (t_obj < t_han) & (t_obj > spec["min_range_m"]) & (t_obj < spec["max_range_m"])
            ok[ok] = np.abs(np.einsum("ij,ij->i", world[ok], normals[ok])) > cos_limit
            local, dist = local[ok], t_obj[ok]
            if not len(dist):
                continue
            noise = self.rng.standard_normal((len(dist), 4)).astype(np.float32)
            ranges = dist + bias + noise[:, 0] * np.interp(dist, table[:, 0], table[:, 1]).astype(np.float32)
            points = local * ranges[:, None]
            points += noise[:, 1:] * (angle_sigma * dist / np.sqrt(2))[:, None].astype(np.float32)
            yield points

    def runway_hangers(self):
        """[x, y, z_top] of the rods that hang the crane runways from the roof structure."""
        half = self.cfg["crane"]["y_limits_m"][1] + 1.5
        z = self.cfg["crane"]["bridge_z_m"] + 0.80
        rods = []
        for x in np.arange(-33.0, 34.0, 11.0):
            for y in (-half, half):
                t, _ = cast(self._hangar_scene, np.array([x, y, z]), np.array([[0, 0, 1]], np.float32))
                if np.isfinite(t[0]):
                    rods.append([float(x), float(y), round(float(z + t[0]), 2)])
        return rods

    # ---- collision oracle (simulator only) ---------------------------------
    def contact(self, points, margin=0.0):
        """Which of the given robot surface points touch the object or hangar."""
        query = o3d.core.Tensor(np.asarray(points, np.float32))
        result = []
        for scene in (self._object_scene, self._hangar_scene):
            result.append(scene.compute_distance(query).numpy() <= margin)
        return result

    def replay_meshes(self):
        """Geometry for drawing the run. Not used by the pipeline."""
        return self._hangar, self._object

    def ground_truth_object(self):
        """For the offline evaluator only."""
        return self._object
