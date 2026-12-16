"""Next-best-station planning from the observed surface only."""

import numpy as np
import open3d as o3d

COVER_RADIUS = 0.0028      # a surface patch counts if a return lands this close
SPACING_GOAL = 0.0045      # coarsest acceptable point spacing when picking a resolution


class Planner:
    def __init__(self, surface, config, eval_points=7000, seed=0):
        self.surface = surface
        self.cfg = config["scanner"]
        self.max_eval = eval_points
        self.rng = np.random.default_rng(seed)
        self.done = []               # (position, divisor)
        self.refresh()

    def step(self, divisor):
        return np.radians(self.cfg["full_resolution_step_deg"] * divisor)

    def scan_time(self, divisor, azimuth_fraction=1.0):
        s = self.cfg["full_resolution_step_deg"] * divisor
        points = (360 / s) * (self.cfg["vertical_fov_deg"] / 2 / s)
        return azimuth_fraction * points / self.cfg["points_per_second"] + self.cfg["station_overhead_s"]

    def window(self, position, margin_deg=12.0):
        """Smallest horizontal sector containing the observed surface.

        Returns (window or None, fraction of a full-dome scan time). The mirror
        sweeps both sides at once, so only sectors under 180 degrees save time.
        """
        delta = self.surface.points - position
        if np.min(np.hypot(delta[:, 0], delta[:, 1])) < 1.0:
            return None, 1.0
        az = np.sort(np.arctan2(delta[:, 1], delta[:, 0]))
        gaps = np.diff(np.append(az, az[0] + 2 * np.pi))
        widest = int(np.argmax(gaps))
        width = 2 * np.pi - gaps[widest] + 2 * np.radians(margin_deg)
        if width >= np.pi:
            return None, 1.0
        start = az[(widest + 1) % len(az)] - np.radians(margin_deg)
        return (float(start + width / 2), float(width / 2)), float(width / np.pi)

    def station_time(self, position, divisor):
        window, fraction = self.window(position)
        extra = 0.0 if window is None else 20.0      # separate target pass
        return self.scan_time(divisor, fraction) + extra, window

    def refresh(self):
        """Call after the map has grown: rebuild normals, occluders, coverage."""
        self.surface.update_normals()
        self.scene, self.box = self.surface.occluder()
        n = len(self.surface.points)
        self.ids = np.arange(n) if n <= self.max_eval else np.sort(
            self.rng.choice(n, self.max_eval, replace=False))
        self.open = np.ones(len(self.ids))
        for position, divisor in self.done:
            self.open *= 1 - self.probability(position, divisor)[0]

    def visibility(self, position):
        """(distance, cos incidence) per evaluation voxel; cos 0 when not visible."""
        points = self.surface.points[self.ids]
        normals = self.surface.normals[self.ids]
        delta = position - points
        dist = np.linalg.norm(delta, axis=1)
        unit = delta / dist[:, None]
        cos = np.einsum("ij,ij->i", unit, normals)
        ok = (cos > 0.17) & (dist > self.cfg["min_range_m"]) & (dist < self.cfg["max_range_m"])
        idx = np.flatnonzero(ok)
        if len(idx):
            # cast from the surface towards the scanner, starting just off the surface
            start = points[idx] + normals[idx] * self.box * 0.9 + unit[idx] * self.box * 0.9
            rest = position - start
            length = np.linalg.norm(rest, axis=1)
            rays = np.concatenate([start, rest / length[:, None]], axis=1).astype(np.float32)
            hit = self.scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            ok[idx] = hit >= length - 0.05
        return dist, np.where(ok, cos, 0.0)

    def probability(self, position, divisor):
        dist, cos = self.visibility(position)
        density = cos / np.maximum(dist * self.step(divisor), 1e-6) ** 2
        return 1 - np.exp(-density * np.pi * COVER_RADIUS ** 2), dist, cos

    def choose_divisor(self, dist, cos, allowed=None):
        allowed = allowed or self.cfg["resolution_divisors"]
        weight = self.open * cos
        if weight.sum() <= 0:
            return max(allowed)
        order = np.argsort(dist)
        cum = np.cumsum(weight[order])
        typical = dist[order][np.searchsorted(cum, 0.75 * cum[-1])]
        for divisor in sorted(allowed, reverse=True):
            if typical * self.step(divisor) <= SPACING_GOAL:
                return divisor
        return min(allowed)

    def evaluate(self, position, allowed=None):
        """Expected newly covered fraction of the observed surface, and resolution."""
        dist, cos = self.visibility(position)
        divisor = self.choose_divisor(dist, cos, allowed)
        density = cos / np.maximum(dist * self.step(divisor), 1e-6) ** 2
        p = 1 - np.exp(-density * np.pi * COVER_RADIUS ** 2)
        return float(np.sum(self.open * p) / max(len(self.ids), 1)), divisor

    def commit(self, position, divisor):
        self.done.append((np.array(position), divisor))
        self.open *= 1 - self.probability(position, divisor)[0]

    def covered_estimate(self):
        return float(1 - self.open.mean()) if len(self.open) else 0.0


def lattice(low, high, spacing):
    xs = np.arange(low[0], high[0] + spacing * 0.5, spacing)
    ys = np.arange(low[1], high[1] + spacing * 0.5, spacing)
    return np.array([[x, y] for x in xs for y in ys])
