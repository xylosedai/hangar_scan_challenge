"""Merge registered scans into one cloud, one measured point per small voxel.

Points stream to disk in spatial tiles; only 4-byte voxel keys stay in memory.
No point is moved, averaged or invented: the first return in a voxel is kept.
"""

import shutil
import tempfile
from pathlib import Path

import numpy as np

SPAN = 1024          # voxels per tile edge


class _Tile:
    __slots__ = ("keys", "pending", "pending_count")

    def __init__(self):
        self.keys = np.empty(0, np.uint32)
        self.pending, self.pending_count = [], 0

    def new_mask(self, keys):
        """keys are sorted and unique; True where not stored yet."""
        mask = np.ones(len(keys), bool)
        for stored in [self.keys, *self.pending]:
            if len(stored):
                at = np.searchsorted(stored, keys)
                at[at == len(stored)] = 0
                mask &= stored[at] != keys
        return mask

    def insert(self, keys):
        self.pending.append(keys)
        self.pending_count += len(keys)
        if len(self.pending) > 6 or self.pending_count > max(100_000, len(self.keys) // 4):
            self.keys = np.sort(np.concatenate([self.keys, *self.pending]), kind="stable")
            self.pending, self.pending_count = [], 0


class TiledCloud:
    def __init__(self, voxel=0.004, workdir=None):
        self.voxel, self.tile = voxel, voxel * SPAN
        self.tiles = {}
        self.count = 0
        self.dir = Path(tempfile.mkdtemp(prefix="cloud_", dir=workdir))

    def add(self, points):
        if not len(points):
            return
        points = np.asarray(points, np.float32)
        q = np.floor(points.astype(np.float64) / self.voxel).astype(np.int64) + (1 << 19)
        keys = (q[:, 0] << 40) | (q[:, 1] << 20) | q[:, 2]
        order = np.argsort(keys)
        keys = keys[order]
        first = np.ones(len(keys), bool)
        first[1:] = keys[1:] != keys[:-1]
        order, keys = order[first], keys[first]
        x, y, z = keys >> 40, (keys >> 20) & 0xFFFFF, keys & 0xFFFFF
        tiles = ((x // SPAN) << 24) | ((y // SPAN) << 12) | (z // SPAN)
        local = (((x % SPAN) << 20) | ((y % SPAN) << 10) | (z % SPAN)).astype(np.uint32)
        by_tile = np.argsort(tiles, kind="stable")     # keeps keys sorted inside a tile
        uniq, starts = np.unique(tiles[by_tile], return_index=True)
        for tile_key, part in zip(uniq.tolist(), np.split(by_tile, starts[1:])):
            entry = self.tiles.get(tile_key)
            if entry is None:
                entry = self.tiles[tile_key] = _Tile()
            part_keys = np.sort(local[part])
            part = part[np.argsort(local[part], kind="stable")]
            fresh = entry.new_mask(part_keys)
            if not fresh.any():
                continue
            entry.insert(part_keys[fresh])
            with open(self.dir / f"{tile_key}.bin", "ab") as handle:
                points[order[part[fresh]]].astype("<f4").tofile(handle)
            self.count += int(fresh.sum())

    def __len__(self):
        return self.count

    def write_ply(self, path):
        if self.count == 0:
            raise RuntimeError("No object points were measured; refusing to write an empty PLY.")
        header = ("ply\nformat binary_little_endian 1.0\n"
                  f"element vertex {self.count}\n"
                  "property float x\nproperty float y\nproperty float z\nend_header\n")
        with open(path, "wb") as out:
            out.write(header.encode("ascii"))
            for tile_key in self.tiles:
                with open(self.dir / f"{tile_key}.bin", "rb") as part:
                    shutil.copyfileobj(part, out, 1 << 24)
        return self.count

    def sample(self, n=200_000, seed=0):
        rng = np.random.default_rng(seed)
        frac = min(1.0, n / max(self.count, 1))
        out = []
        for tile_key in self.tiles:
            data = np.fromfile(self.dir / f"{tile_key}.bin", "<f4").reshape(-1, 3)
            out.append(data[rng.random(len(data)) < frac])
        return np.concatenate(out)

    def close(self):
        shutil.rmtree(self.dir, ignore_errors=True)
