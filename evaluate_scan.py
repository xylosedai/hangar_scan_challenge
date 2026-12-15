"""Offline evaluator. Ground-truth object STL is used only in this tool."""

import argparse
import json
from pathlib import Path

import open3d as o3d
import numpy as np
import trimesh

from evaluation.scoring import evaluate_point_cloud
from simulation.staging import stage_object_on_hangar_floor


def main():
    parser = argparse.ArgumentParser(
        description="Offline scan error and 3 mm surface coverage evaluation"
    )
    parser.add_argument("--hangar", required=True, help="Hangar STL used by the scan run")
    parser.add_argument("--object", required=True, help="Ground-truth object STL (evaluation only)")
    parser.add_argument("--scan", required=True, help="Generated scan PLY")
    parser.add_argument("--seed", type=int, default=7, help="Same staging seed used by main.py")
    parser.add_argument("--samples", type=int, default=200000)
    parser.add_argument("--output", help="Optional JSON report path")
    args = parser.parse_args()

    hangar = trimesh.load_mesh(args.hangar, process=False)
    obj = trimesh.load_mesh(args.object, process=False)
    if not isinstance(hangar, trimesh.Trimesh) or len(hangar.faces) == 0:
        parser.error("Hangar STL did not load as a non-empty triangle mesh")
    if not isinstance(obj, trimesh.Trimesh) or len(obj.faces) == 0:
        parser.error("Object STL did not load as a non-empty triangle mesh")

    staged_obj, _ = stage_object_on_hangar_floor(
        obj, hangar, np.random.default_rng(args.seed)
    )
    scan = o3d.io.read_point_cloud(args.scan)
    result = evaluate_point_cloud(
        staged_obj,
        scan.points,
        sample_count=args.samples,
        seed=args.seed + 10000,
    )
    result["scan_file"] = str(args.scan)
    result["ground_truth_object_file"] = str(args.object)
    result["staging_seed"] = args.seed

    serialized = json.dumps(result, indent=2)
    if args.output:
        Path(args.output).parent.mkdir(parents=True, exist_ok=True)
        Path(args.output).write_text(serialized + "\n")
    print(serialized)


if __name__ == "__main__":
    main()
