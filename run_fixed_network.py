"""Fixed OS1 network experiment; placement uses hangar geometry only."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import trimesh
import yaml

from evaluation.scoring import evaluate_point_cloud
from pipeline.export import export_ply
from simulation.coverage import estimate_surface_coverage
from simulation.lidar import LidarSpec, lidar_rays, look_at_lidar_rotation
from simulation.raycasting import simulate_depth_capture
from simulation.staging import stage_object_on_hangar_floor


def _rotation_from_error(rng, sigma_deg):
    vector = rng.normal(0.0, np.deg2rad(sigma_deg), 3)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    axis = vector / angle
    x, y, z = axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + np.sin(angle) * cross + (1.0 - np.cos(angle)) * (cross @ cross)


def _stable_seed(seed, name, salt=0):
    return int(seed + salt + sum((i + 1) * ord(c) for i, c in enumerate(name)))


def _hangar_layouts(bounds):
    lower, upper = np.asarray(bounds)
    center = (lower + upper) / 2.0
    # Keep optical centers inside the shell and away from doors/wall faces.
    xlo, xhi = lower[0] + 3.5, upper[0] - 3.5
    ylo, yhi = lower[1] + 3.5, upper[1] - 3.5
    low_xy = [
        (xlo, ylo), (center[0], ylo), (xhi, ylo), (xhi, center[1]),
        (xhi, yhi), (center[0], yhi), (xlo, yhi), (xlo, center[1]),
    ]
    low = [(f"low_{i:02d}", np.array([x, y, 2.44]), np.array([center[0], center[1], 8.0]))
           for i, (x, y) in enumerate(low_xy)]

    # Upper-wall corner mounts look down and across the generic work volume.
    upper_xy = [(xlo + 3.0, ylo + 3.0), (xhi - 3.0, ylo + 3.0),
                (xhi - 3.0, yhi - 3.0), (xlo + 3.0, yhi - 3.0)]
    upper = [(f"upper_{i:02d}", np.array([x, y, 20.0]), np.array([center[0], center[1], 7.0]))
             for i, (x, y) in enumerate(upper_xy)]

    # Four overhead stations sit below the eaves and point down into the
    # hangar. Exact points derive only from the hangar bounds.
    ceiling_xy = [(center[0] + dx, center[1] + dy)
                  for dx, dy in [(-15, -12), (15, -12), (15, 12), (-15, 12)]]
    ceiling = [(f"ceiling_{i:02d}", np.array([x, y, 22.0]), np.array([x, y, 5.0]))
               for i, (x, y) in enumerate(ceiling_xy)]
    return low, upper, ceiling


def _candidate_poses(bounds):
    lower, upper = np.asarray(bounds)
    center = (lower + upper) / 2.0
    low, upper_wall, ceiling = _hangar_layouts(bounds)
    candidates = []
    # More possible wall and ceiling mount locations than the fixed layouts.
    perimeter_xy = []
    for fraction in np.linspace(0.12, 0.88, 5):
        perimeter_xy.extend([
            (lower[0] + 3.5, lower[1] + fraction * (upper[1] - lower[1])),
            (upper[0] - 3.5, lower[1] + fraction * (upper[1] - lower[1])),
            (lower[0] + fraction * (upper[0] - lower[0]), lower[1] + 3.5),
            (lower[0] + fraction * (upper[0] - lower[0]), upper[1] - 3.5),
        ])
    positions = []
    for index, (x, y) in enumerate(perimeter_xy):
        for z in (2.44, 11.0, 20.0):
            positions.append((f"wall_{index:02d}_{int(z)}", np.array([x, y, z])))
    for x in np.linspace(center[0] - 20, center[0] + 20, 3):
        for y in np.linspace(center[1] - 15, center[1] + 15, 3):
            positions.append((f"ceiling_grid_{len(positions):02d}", np.array([x, y, 22.0])))

    aim_targets = [np.array([center[0] + dx, center[1] + dy, z])
                   for dx, dy in [(-18, -15), (0, -15), (18, -15),
                                  (-18, 0), (0, 0), (18, 0),
                                  (-18, 15), (0, 15), (18, 15)]
                   for z in (4.0, 10.0, 16.0)]
    for name, position in positions:
        for target_index, target in enumerate(aim_targets):
            candidates.append((f"{name}_aim{target_index:02d}", position, target))
    return candidates


def _volume_coverage_mask(position, rotation, target_points, spec):
    local = (target_points - position) @ rotation
    ranges = np.linalg.norm(target_points - position, axis=1)
    elevation = np.arctan2(local[:, 2], np.hypot(local[:, 0], local[:, 1]))
    return ((ranges >= spec.min_range_m) & (ranges <= spec.max_range_m)
            & (np.abs(elevation) <= np.deg2rad(spec.vertical_fov_deg) / 2.0))


def optimize_twenty_sensor_layout(bounds, spec):
    """Greedy coverage of a uniform hangar-volume grid, never the aircraft."""
    lower, upper = np.asarray(bounds)
    interior_lower, interior_upper = lower + [5, 5, 2], upper - [5, 5, 2]
    axes = [np.linspace(interior_lower[i], interior_upper[i], n)
            for i, n in enumerate((9, 9, 7))]
    target_points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    candidates = _candidate_poses(bounds)
    masks = []
    for _, position, target in candidates:
        rotation = look_at_lidar_rotation(position, target)
        masks.append(_volume_coverage_mask(position, rotation, target_points, spec))

    selected = []
    covered = np.zeros(len(target_points), dtype=bool)
    available = set(range(len(candidates)))
    while len(selected) < 20 and available:
        best = max(available, key=lambda idx: int(np.count_nonzero(masks[idx] & ~covered)))
        selected.append(best)
        covered |= masks[best]
        chosen_position = candidates[best][1]
        # One physical sensor per mount; don't select multiple aim poses at
        # essentially the same mount location.
        available = {idx for idx in available
                     if np.linalg.norm(candidates[idx][1] - chosen_position) > 1.0}
    poses = [(candidates[i][0], candidates[i][1], candidates[i][2]) for i in selected]
    return poses, {
        "objective": "greedy coverage of uniform hangar volume grid; aircraft STL unused",
        "grid_point_count": int(len(target_points)),
        "grid_coverage_percent": 100.0 * float(np.mean(covered)),
        "mount_candidate_count": len(candidates),
    }


def _make_spec(sensor_cfg, uncertainty_cfg):
    return LidarSpec(
        vertical_fov_deg=sensor_cfg["vertical_fov_deg"],
        channel_count=sensor_cfg["channel_count"],
        horizontal_samples=sensor_cfg["horizontal_samples"],
        rotation_rate_hz=sensor_cfg["rotation_rate_hz"],
        min_range_m=sensor_cfg["min_range_m"],
        max_range_m=sensor_cfg["max_range_m"],
        range_noise_sigma_m=0.010,
        pose_position_sigma_m=uncertainty_cfg["per_sensor_calibration_translation_sigma_m"],
        pose_angle_sigma_deg=uncertainty_cfg["per_sensor_calibration_angle_sigma_deg"],
        range_noise_distance_edges_m=tuple(sensor_cfg["range_noise_distance_edges_m"]),
        range_noise_sigma_by_band_m=tuple(sensor_cfg["range_noise_sigma_by_band_m"]),
        max_range_detection_probability=sensor_cfg["range_end_detection_probability"],
        detection_probability_falloff_exponent=sensor_cfg["detection_probability_falloff_exponent_assumption"],
    )


def _scan_layout(name, poses, obj, hangar, spec, seed, uncertainty_cfg, samples):
    scan_start = time.perf_counter()
    common_rng = np.random.default_rng(_stable_seed(seed, name, 900000))
    shared_translation = common_rng.normal(
        0.0, uncertainty_cfg["shared_hangar_frame_translation_sigma_m"], 3
    )
    shared_rotation = _rotation_from_error(
        common_rng, uncertainty_cfg["shared_hangar_frame_angle_sigma_deg"]
    )
    scan_clouds = []
    sensor_records = []
    per_sensor_visibility = []
    generic_center = (hangar.bounds[0] + hangar.bounds[1]) / 2.0
    for sensor_id, (sensor_name, nominal_position, target) in enumerate(poses):
        sensor_rng = np.random.default_rng(_stable_seed(seed, sensor_name, 10000))
        nominal_rotation = look_at_lidar_rotation(nominal_position, target)

        # True mechanical placement error is drawn once for this fixed unit.
        actual_position = nominal_position + sensor_rng.normal(
            0.0, uncertainty_cfg["mounting_translation_sigma_m"], 3
        )
        actual_rotation = nominal_rotation @ _rotation_from_error(
            sensor_rng, uncertainty_cfg["mounting_angle_sigma_deg"]
        )
        origins, directions = lidar_rays(actual_position, actual_rotation, spec)
        measured, hits, ray_count, _ = simulate_depth_capture(
            obj, hangar, origins, directions, spec, sensor_rng
        )

        # The solver uses nominal mounts plus an independent per-unit survey
        # residual; it never receives true object or true mount geometry.
        estimated_position = actual_position + sensor_rng.normal(
            0.0, uncertainty_cfg["per_sensor_calibration_translation_sigma_m"], 3
        )
        estimated_rotation = actual_rotation @ _rotation_from_error(
            sensor_rng, uncertainty_cfg["per_sensor_calibration_angle_sigma_deg"]
        )
        sensor_frame = (measured - actual_position) @ actual_rotation
        estimated_world = sensor_frame @ estimated_rotation.T + estimated_position
        estimated_world = estimated_world @ shared_rotation.T + shared_translation
        scan_clouds.append(estimated_world)

        visibility = estimate_surface_coverage(
            obj, hangar, samples, actual_position, actual_rotation, spec
        )
        per_sensor_visibility.append(visibility)
        sensor_records.append({
            "sensor_id": sensor_id,
            "sensor_name": sensor_name,
            "nominal_position_m": nominal_position.tolist(),
            "nominal_aim_point_m": target.tolist(),
            "rays_cast": ray_count,
            "object_returns": hits,
            "mounting_translation_error_m": float(np.linalg.norm(actual_position - nominal_position)),
        })

    points = np.vstack([cloud for cloud in scan_clouds if len(cloud)])
    visibility_counts = np.sum(np.asarray(per_sensor_visibility, dtype=np.uint8), axis=0)
    report = {
        "configuration": name,
        "sensor_count": len(poses),
        "simultaneous_acquisition_time_s": 1.0 / spec.rotation_rate_hz,
        "simulation_wallclock_seconds": float(time.perf_counter() - scan_start),
        "sensors": sensor_records,
        "point_count": int(len(points)),
        "data_volume_xyz_float32_bytes_estimate": int(len(points) * 3 * 4),
        "simulated_visible_surface_percent": 100.0 * float(np.mean(visibility_counts > 0)),
        "surface_samples_visible_from_multiple_sensors_percent": 100.0 * float(np.mean(visibility_counts > 1)),
        "surface_sample_visibility_histogram": {
            str(k): int(np.count_nonzero(visibility_counts == k))
            for k in range(len(poses) + 1)
            if np.count_nonzero(visibility_counts == k)
        },
        "shared_frame_translation_error_m": float(np.linalg.norm(shared_translation)),
        "shared_frame_rotation_error_deg": float(np.rad2deg(np.arccos(np.clip((np.trace(shared_rotation) - 1) / 2, -1, 1)))),
    }
    return points, report


def run_experiment(args):
    cfg = yaml.safe_load(Path(args.config).read_text())
    sensor_cfg = cfg["sensor"]
    with open(args.hangar, "rb") as _:
        hangar = trimesh.load_mesh(args.hangar, process=False)
    object_template = trimesh.load_mesh(args.object, process=False)
    obj, _ = stage_object_on_hangar_floor(
        object_template, hangar, np.random.default_rng(args.seed)
    )
    samples, _ = trimesh.sample.sample_surface(
        obj, args.visibility_samples, seed=args.seed + 10000
    )
    low, upper, ceiling = _hangar_layouts(hangar.bounds)
    center = (hangar.bounds[0] + hangar.bounds[1]) / 2.0
    lower, upper_bounds = hangar.bounds
    baseline_positions = [
        (np.array([center[0], lower[1] + 2.5, 20.0]), np.array([center[0], center[1], 8.0])),
        (np.array([upper_bounds[0] - 2.5, center[1], 20.0]), np.array([center[0], center[1], 8.0])),
        (np.array([center[0], upper_bounds[1] - 2.5, 20.0]), np.array([center[0], center[1], 8.0])),
        (np.array([lower[0] + 2.5, center[1], 20.0]), np.array([center[0], center[1], 8.0])),
    ]
    four_baseline = [(f"baseline_midpoint_{i:02d}", p, t)
                     for i, (p, t) in enumerate(baseline_positions)]
    optimized, optimizer_report = optimize_twenty_sensor_layout(
        hangar.bounds, _make_spec(sensor_cfg, cfg["uncertainty"]["nominal"])
    )

    cases = [
        ("baseline_4", four_baseline, "nominal"),
        ("low_8", low, "nominal"),
        ("low8_upper4", low + upper, "nominal"),
        ("low8_upper4_ceiling4", low + upper + ceiling, "nominal"),
        ("optimized_20", optimized, "nominal"),
        ("optimized_20_surveyed", optimized, "surveyed"),
        ("optimized_20_poor_calibration", optimized, "poor"),
    ]
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    results = {
        "experiment": "fixed multi-height OS1 network",
        "seed": args.seed,
        "sensor_model": sensor_cfg["model"],
        "datasheet": sensor_cfg["datasheet"],
        "range_noise_model": {
            "type": "published range-banded 1-sigma precision",
            "distance_edges_m": sensor_cfg["range_noise_distance_edges_m"],
            "sigma_by_band_m": sensor_cfg["range_noise_sigma_by_band_m"],
            "reflectivity_assumption_percent": sensor_cfg["reflectivity_assumption_percent"],
            "detection_probability_at_max_range_published": sensor_cfg["range_end_detection_probability"],
            "probability_falloff_exponent_assumption": sensor_cfg["detection_probability_falloff_exponent_assumption"],
        },
        "placement_boundary": "Mount positions and aim points derive from hangar bounds/volume only; aircraft mesh is used solely for ray synthesis and offline scoring.",
        "optimizer": optimizer_report,
        "configuration_results": [],
    }

    for case_name, poses, error_profile in cases:
        uncertainty_cfg = cfg["uncertainty"][error_profile]
        points, run_report = _scan_layout(
            case_name, poses, obj, hangar,
            _make_spec(sensor_cfg, uncertainty_cfg), args.seed,
            uncertainty_cfg, samples,
        )
        ply_path = output_dir / f"{case_name}.ply"
        export_ply(points, ply_path)
        run_report["actual_ply_bytes"] = ply_path.stat().st_size
        run_report["sensor_price_usd_sourced"] = len(poses) * cfg["sensor_cost"]["price_usd"]
        run_report["mount_price_usd_assumption"] = (
            len(poses) * cfg["sensor_cost"]["mount_price_usd_assumption"]
        )
        run_report["estimated_sensor_plus_mount_cost_usd"] = (
            run_report["sensor_price_usd_sourced"] + run_report["mount_price_usd_assumption"]
        )
        run_report["mount_price_note"] = cfg["sensor_cost"]["mount_price_note"]
        run_report["cost_exclusions"] = cfg["sensor_cost"]["price_note"]
        score = evaluate_point_cloud(
            obj, points, sample_count=args.score_samples, seed=args.seed + 10000
        )
        run_report["offline_score"] = score
        run_report["uncertainty_profile"] = error_profile
        run_report["mount_and_calibration_assumptions"] = uncertainty_cfg
        report_path = output_dir / f"{case_name}.json"
        report_path.write_text(json.dumps(run_report, indent=2) + "\n")
        results["configuration_results"].append({
            "configuration": case_name,
            "sensor_count": len(poses),
            "point_count": run_report["point_count"],
            "actual_ply_bytes": run_report["actual_ply_bytes"],
            "cost_usd_sensor_and_mount": run_report["estimated_sensor_plus_mount_cost_usd"],
            "coverage_3mm_percent": score["surface_coverage_percent_sampled"],
            "coverage_100mm_percent": score["surface_coverage_100mm_percent_sampled"],
            "point_to_surface_rms_m": score["point_to_surface_rms_m"],
            "region_breakdown": score["region_breakdown"],
            "visible_surface_percent": run_report["simulated_visible_surface_percent"],
            "overlap_surface_percent": run_report["surface_samples_visible_from_multiple_sensors_percent"],
            "uncertainty_profile": error_profile,
            "report": str(report_path),
            "ply": str(ply_path),
        })

    summary_path = output_dir / "summary.json"
    summary_path.write_text(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hangar", default="assets/Hangar_model.stl")
    parser.add_argument("--object", default="assets/b787_10.stl")
    parser.add_argument("--config", default="config/fixed_network.yaml")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--score-samples", type=int, default=200000)
    parser.add_argument("--visibility-samples", type=int, default=20000)
    parser.add_argument("--output-dir", default="output/fixed_network_seed42")
    run_experiment(parser.parse_args())


if __name__ == "__main__":
    main()
