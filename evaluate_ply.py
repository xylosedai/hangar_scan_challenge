"""Offline score of a mission's PLY against the ground truth (evaluation only).

    python evaluate_ply.py --object assets/b787_10.stl --scan output/scan.ply --seed 42
"""

import argparse
import json

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from evaluation.scoring import point_to_surface_distances
from simulation.staging import stage_object_on_hangar_floor


def read_ply(path):
    with open(path, "rb") as handle:
        count = None
        while True:
            line = handle.readline().decode("ascii").strip()
            if line.startswith("element vertex"):
                count = int(line.split()[-1])
            if line == "end_header":
                break
        offset = handle.tell()
    return np.memmap(path, dtype="<f4", mode="r", offset=offset, shape=(count, 3))


def score(object_mesh, points, samples=200_000, seed=7, chunk=4_000_000):
    surface, _ = trimesh.sample.sample_surface(object_mesh, samples, seed=seed)
    covered3 = np.zeros(samples, bool)
    for start in range(0, len(points), chunk):
        part = np.asarray(points[start:start + chunk], float)
        near = np.all((surface >= part.min(0) - 0.003) & (surface <= part.max(0) + 0.003), axis=1)
        todo = np.flatnonzero(near & ~covered3)
        if len(todo):   # is any point of this chunk within 3 mm of each sample?
            d, _ = cKDTree(part).query(surface[todo], k=1, distance_upper_bound=0.003, workers=-1)
            covered3[todo[np.isfinite(d)]] = True
    covered = {0.003: covered3}
    cloud_tree_step = max(1, len(points) // 8_000_000)
    thinned = np.asarray(points[::cloud_tree_step], float)
    nearest, _ = cKDTree(thinned).query(surface, k=1, workers=-1)
    covered[0.010] = (nearest <= 0.010) | covered[0.003]
    covered[0.100] = (nearest <= 0.100) | covered[0.003]
    rng = np.random.default_rng(seed)
    pick = np.sort(rng.choice(len(points), min(len(points), 2_000_000), replace=False))
    error = point_to_surface_distances(object_mesh, points[pick])
    scored = error[error <= 0.100]
    return {
        "point_count": int(len(points)),
        "coverage_3mm_percent": 100 * float(covered[0.003].mean()),
        "coverage_10mm_percent": 100 * float(covered[0.010].mean()),
        "coverage_100mm_percent": 100 * float(covered[0.100].mean()),
        "rms_point_error_mm": 1000 * float(np.sqrt(np.mean(scored ** 2))),
        "points_over_100mm_percent": 100 * float(np.mean(error > 0.100)),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--hangar", default="assets/Hangar_model.stl")
    ap.add_argument("--object", required=True)
    ap.add_argument("--scan", required=True)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--output")
    args = ap.parse_args()
    hangar = trimesh.load_mesh(args.hangar, process=False)
    obj, _ = stage_object_on_hangar_floor(
        trimesh.load_mesh(args.object, process=False), hangar, np.random.default_rng(args.seed))
    result = score(obj, read_ply(args.scan))
    print(json.dumps(result, indent=2))
    if args.output:
        open(args.output, "w").write(json.dumps(result, indent=2) + "\n")
