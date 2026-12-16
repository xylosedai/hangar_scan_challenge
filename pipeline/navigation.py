"""Rover grid planner and crane clearance checks, from the pipeline's own map."""

import heapq

import numpy as np
from scipy import ndimage

CELL = 0.25
ROBOT_SEPARATION = 1.45      # centre to centre, rover footprint diagonal plus margin


class FloorGrid:
    def __init__(self, bounds, static_obstacles, radius, ceiling=1.9):
        self.origin = bounds[0, :2]
        self.shape = tuple(np.ceil((bounds[1, :2] - bounds[0, :2]) / CELL).astype(int))
        self.radius = radius
        self.ceiling = ceiling
        self.raw = np.zeros(self.shape, bool)
        self.raw[[0, -1], :] = True
        self.raw[:, [0, -1]] = True
        self.add(static_obstacles)

    def index(self, xy):
        i = np.floor((np.asarray(xy) - self.origin) / CELL).astype(int)
        return np.clip(i, 0, np.array(self.shape) - 1)

    def centre(self, ij):
        return self.origin + (np.asarray(ij) + 0.5) * CELL

    def add(self, points):
        """Mark anything the rover or its mast could hit."""
        if len(points):
            low = points[(points[:, 2] > 0.06) & (points[:, 2] < self.ceiling)]
            if len(low):
                i = self.index(low[:, :2])
                self.raw[i[:, 0], i[:, 1]] = True

    def blocked(self, others=()):
        distance = ndimage.distance_transform_edt(~self.raw) * CELL
        grid = distance < self.radius
        if len(others):      # keep clear of where other robots are, or are about to be
            taken = np.zeros(self.shape, bool)
            i = self.index(np.asarray(others))
            taken[i[:, 0], i[:, 1]] = True
            grid |= ndimage.distance_transform_edt(~taken) * CELL < ROBOT_SEPARATION
        return grid


def distances_from(grid, start):
    """Dijkstra over free cells; returns (distance in metres, parent array)."""
    nx, ny = grid.shape
    blocked = grid.ravel().tolist()
    dist = [np.inf] * (nx * ny)
    parent = [-1] * (nx * ny)
    s = int(start[0]) * ny + int(start[1])
    dist[s] = 0.0
    heap = [(0.0, s)]
    moves = [(-ny, CELL), (ny, CELL), (-1, CELL), (1, CELL),
             (-ny - 1, CELL * 1.414), (-ny + 1, CELL * 1.414),
             (ny - 1, CELL * 1.414), (ny + 1, CELL * 1.414)]
    while heap:
        d, node = heapq.heappop(heap)
        if d > dist[node]:
            continue
        for step, cost in moves:
            nxt = node + step
            if 0 <= nxt < nx * ny and not blocked[nxt] and d + cost < dist[nxt]:
                dist[nxt] = d + cost
                parent[nxt] = node
                heapq.heappush(heap, (d + cost, nxt))
    return np.array(dist).reshape(nx, ny), parent


def trace(parent, shape, goal):
    ny = shape[1]
    node = int(goal[0]) * ny + int(goal[1])
    path = []
    while node >= 0:
        path.append((node // ny, node % ny))
        node = parent[node]
    return path[::-1]


class HeightMap:
    """Highest observed point per cell, used to keep the crane mast clear."""

    def __init__(self, bounds):
        self.origin = bounds[0, :2]
        self.shape = tuple(np.ceil((bounds[1, :2] - bounds[0, :2]) / CELL).astype(int))
        self.top = np.zeros(self.shape)

    def add(self, points):
        if len(points):
            i = np.floor((points[:, :2] - self.origin) / CELL).astype(int)
            ok = np.all((i >= 0) & (i < self.shape), axis=1)
            np.maximum.at(self.top, (i[ok, 0], i[ok, 1]), points[ok, 2])

    def under(self, xy, radius):
        i = np.floor((np.asarray(xy) - self.origin) / CELL).astype(int)
        r = int(np.ceil(radius / CELL))
        x0, y0 = np.maximum(i - r, 0)
        patch = self.top[x0:i[0] + r + 1, y0:i[1] + r + 1]
        return float(patch.max()) if patch.size else 0.0


def clear_line(grid, origin, a, b):
    """True if the straight segment a-b only crosses free cells."""
    steps = max(int(np.linalg.norm(b - a) / (CELL / 3)), 1)
    p = a + (b - a) * np.linspace(0, 1, steps + 1)[:, None]
    i = np.clip(np.floor((p - origin) / CELL).astype(int), 0, np.array(grid.shape) - 1)
    return not grid[i[:, 0], i[:, 1]].any()


def shortcut(grid, origin, points):
    """Fewest straight legs through a cell path, so the rover stops to turn less often."""
    out, i = [points[0]], 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not clear_line(grid, origin, points[i], points[j]):
            j -= 1
        out.append(points[j])
        i = j
    return out
