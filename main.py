import argparse
import json
from pathlib import Path
import numpy as np
import trimesh
import yaml
import open3d as o3d
from pipeline.registration import register_scans

from simulation.camera import perturb_pose
from simulation.lidar import (
    LidarSpec,
    look_at_lidar_rotation,
    lidar_rays,
)
from simulation.raycasting import simulate_depth_capture
from pipeline.export import reconstruct_world_points, export_ply
from simulation.coverage import estimate_surface_coverage
from pipeline.estimate import estimate_object_geometry
from pipeline.viewpoint_planner import select_next_viewpoint


def load_mesh(path, name):
    mesh = trimesh.load_mesh(path, process=False)
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise RuntimeError(f"{name} did not load as a non-empty triangle mesh: {path}")
    return mesh

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hangar", required=True)
    ap.add_argument("--object", required=True)
    ap.add_argument("--config", default="config/sensors.yaml")
    ap.add_argument("--output", default="output/scan.ply")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument(
        "--placement",
        choices=["fixed"],
        default="fixed",
        help="Fixed sensor positions for the initial LiDAR baseline",
    )
    ap.add_argument(
        "--layout",
        choices=["corners", "midpoints"],
        default="midpoints",
        help="Fixed sensor arrangement",
    )
    ap.add_argument(
        "--mobile-sensor",
        choices=["viewpoint", "rail", "none"],
        default="viewpoint",
        help="Additional mobile sensor strategy",
    )
    args = ap.parse_args()

    rng = np.random.default_rng(args.seed)
    hangar = load_mesh(args.hangar, "Hangar")
    obj = load_mesh(args.object, "Object")

    # Development placement: randomized horizontal position and heading.
    # The object remains at its original height.
    obj = obj.copy()

    # Center the object around its own XY origin.
    center_xy = obj.bounding_box.centroid[:2].copy()
    obj.apply_translation([-center_xy[0], -center_xy[1], 0.0])

    # Random heading around the vertical (Z) axis.
    heading = rng.uniform(0.0, 2.0 * np.pi)
    rotation = trimesh.transformations.rotation_matrix(
        heading, [0, 0, 1]
    )
    obj.apply_transform(rotation)

    # Random horizontal position, keeping the object near the hangar center.
    object_x = rng.uniform(-4.0, 4.0)
    object_y = rng.uniform(-4.0, 4.0)
    obj.apply_translation([object_x, object_y, 0.0])

    cfg = yaml.safe_load(Path(args.config).read_text())["sensor"]
    spec = LidarSpec(
        vertical_fov_deg=cfg["vertical_fov_deg"],
        channel_count=cfg["channel_count"],
        horizontal_samples=cfg["horizontal_samples"],
        rotation_rate_hz=cfg["rotation_rate_hz"],
        min_range_m=cfg["min_range_m"],
        max_range_m=cfg["max_range_m"],
        range_noise_sigma_m=cfg["range_noise_sigma_m"],
        pose_position_sigma_m=cfg["pose_position_sigma_m"],
        pose_angle_sigma_deg=cfg["pose_angle_sigma_deg"],
    )

    all_pipeline_points = []

    total_surface_area = float(np.sum(obj.area_faces))

    # Uniform random samples across the object's surface.
    # Each sample represents approximately the same surface area.
    coverage_samples, _ = trimesh.sample.sample_surface(
        obj,
        20000,
        seed=args.seed + 10000,
    )

    coverage_union = np.zeros(len(coverage_samples), dtype=bool)
    initial_coverage_union = np.zeros(len(coverage_samples), dtype=bool)

    # Offline simulation benchmark: choose camera positions greedily.
    layouts = {
        "corners": [
            (-38.0, -34.0, 20.0),
            ( 38.0, -34.0, 20.0),
            (-38.0,  34.0, 20.0),
            ( 38.0,  34.0, 20.0),
        ],
        "midpoints": [
            (  0.0, -34.0, 20.0),
            ( 38.0,   0.0, 20.0),
            (  0.0,  34.0, 20.0),
            (-38.0,   0.0, 20.0),
        ],
    }

    camera_positions = layouts[args.layout]
    selected_indices = []

    target = np.array([
        hangar.bounds.mean(axis=0)[0],
        hangar.bounds.mean(axis=0)[1],
        8.0,
    ])

    print("Sensor layout:", args.layout)
    print("Selected sensor positions:", camera_positions)

    report = {
        "prototype": "ouster_os1_lidar_raycast",
        "placement_strategy": args.placement,
        "selected_candidate_indices": selected_indices,
        "seed": args.seed,
        "sensor_model": cfg["model"],
        "warning": "Provisional sensor model and fixed centered object placement; not final challenge-compliant configuration.",
        "sensors": [],
        "sensor_layout": args.layout,
    }

    for i, position in enumerate(camera_positions):
        position = np.asarray(position, dtype=float)
        rotation = look_at_lidar_rotation(position, target)
        origins, directions = lidar_rays(position, rotation, spec)

        # Truth-side simulation: object and hangar meshes are used only to synthesize returns.
        measured_points, hits, rays, visible_faces = simulate_depth_capture(
            obj, hangar, origins, directions, spec, rng
        )

        sensor_visible = estimate_surface_coverage(
            obj,
            hangar,
            coverage_samples,
            position,
            rotation,
            spec,
        )

        coverage_union |= sensor_visible
        initial_coverage_union |= sensor_visible

        sensor_coverage_percent = 100.0 * np.mean(sensor_visible)
        sensor_coverage_area = (
                total_surface_area * np.mean(sensor_visible)
        )

        # Pipeline-side pose estimate: only noisy estimated pose is used for reconstruction.
        p_est, R_est = perturb_pose(position, rotation, spec, rng)
        # Convert the simulated measurement into the sensor's local frame on the
        # simulator side. Only local measurements and the noisy pose estimate cross
        # into the pipeline.
        points_sensor_frame = (measured_points - position) @ rotation
        pipeline_points = reconstruct_world_points(
            points_sensor_frame, p_est, R_est
        )
        all_pipeline_points.append(pipeline_points)
        report["sensors"].append({
            "sensor_id": i,
            "estimated_pose_used_by_pipeline": {
                "position_m": p_est.tolist(),
                "rotation_sensor_to_world": R_est.tolist(),
            },
            "rays_cast": rays,
            "object_returns": hits,
            "estimated_surface_area_seen_m2": sensor_coverage_area,
            "visible_surface_samples": int(np.count_nonzero(sensor_visible)),
            "estimated_coverage_percent": sensor_coverage_percent,
            "placement_method": "fixed_four_sensor_baseline",
            "selected_candidate_indices": selected_indices,
        })


    # ---------------------------------------------------------
    # Mobile sensor experiment
    # The planner receives only the initial point cloud and
    # known hangar/rail geometry. Meshes are used only by the
    # simulator to generate sensor measurements.
    # ---------------------------------------------------------

    initial_points = np.vstack(all_pipeline_points)

    estimated_geometry = estimate_object_geometry(initial_points)
    estimated_center = estimated_geometry["center"]

    if args.mobile_sensor == "viewpoint":
        next_position, viewpoint_angle = select_next_viewpoint(
            estimated_geometry,
            camera_positions,
            hangar.bounds,
        )
        mobile_positions = [next_position]

    elif args.mobile_sensor == "rail":
        # Straight ceiling rail running along the hangar X axis.
        rail_y = 0.0
        rail_z = 27.0

        rail_x_positions = np.linspace(-30.0, 30.0, 3)

        mobile_positions = [
            np.array([x, rail_y, rail_z])
            for x in rail_x_positions
        ]

    else:
        mobile_positions = []

    mobile_coverage_union = np.zeros(
        len(coverage_samples), dtype=bool
    )

    mobile_reports = []

    for i, position in enumerate(mobile_positions):
        rotation = look_at_lidar_rotation(position, estimated_center)

        origins, directions = lidar_rays(
            position, rotation, spec
        )

        # Simulator-side measurement generation.
        measured_points, hits, rays, _ = simulate_depth_capture(
            obj,
            hangar,
            origins,
            directions,
            spec,
            rng,
        )

        # Pipeline-side pose estimate and reconstruction.
        p_est, R_est = perturb_pose(
            position, rotation, spec, rng
        )

        points_sensor_frame = (
            measured_points - position
        ) @ rotation

        pipeline_points = reconstruct_world_points(
            points_sensor_frame,
            p_est,
            R_est,
        )

        all_pipeline_points.append(pipeline_points)

        # Evaluation only: actual mesh is not given to the planner.
        visible = estimate_surface_coverage(
            obj,
            hangar,
            coverage_samples,
            position,
            rotation,
            spec,
        )

        mobile_coverage_union |= visible
        coverage_union |= visible

        mobile_reports.append({
            "stop": i,
            "position_m": position.tolist(),
            "rays_cast": rays,
            "object_returns": hits,
            "visible_surface_samples": int(
                np.count_nonzero(visible)
            ),
            "estimated_pose_used_by_pipeline": {
                "position_m": p_est.tolist(),
                "rotation_sensor_to_world": R_est.tolist(),
            },
        })

    initial_coverage_percent = (
        100.0 * np.mean(initial_coverage_union)
    )

    final_coverage_percent = (
        100.0 * np.mean(coverage_union)
    )

    mobile_only_percent = (
        100.0 * np.mean(mobile_coverage_union)
    )

    print("Mobile sensor strategy:", args.mobile_sensor)
    print(
        "Initial four-LiDAR coverage:",
        round(initial_coverage_percent, 2), "%"
    )
    print(
        "Final coverage:",
        round(final_coverage_percent, 2), "%"
    )
    print(
        "Additional coverage gained:",
        round(final_coverage_percent - initial_coverage_percent, 2),
        "percentage points"
    )

    print(
        "Mobile sensor stops:",
        len(mobile_positions)
    )

    print(
        "Mobile sensor returns:",
        sum(item["object_returns"] for item in mobile_reports)
    )

    report["mobile_sensor"] = {
        "strategy": args.mobile_sensor,
        "stops": mobile_reports,
        "rail_travel_distance_m": (
            float(np.sum([
                np.linalg.norm(
                    mobile_positions[i + 1] - mobile_positions[i]
                )
                for i in range(len(mobile_positions) - 1)
            ]))
            if len(mobile_positions) > 1 else 0.0
        ),
        "estimated_mobile_only_coverage_percent": mobile_only_percent,
        "initial_coverage_percent": initial_coverage_percent,
        "final_coverage_percent": final_coverage_percent,
        "additional_coverage_percentage_points": (
            final_coverage_percent - initial_coverage_percent
        ),
    }

    report["object_estimate"] = {
        "center_m": estimated_geometry["center"].tolist(),
        "dimensions_m": estimated_geometry["dimensions"].tolist(),
        "point_count": estimated_geometry["point_count"],
    }

    print(
        "Estimated object dimensions:",
        np.round(estimated_geometry["dimensions"], 2)
    )

    registered_scans, registration_reports = register_scans(
        all_pipeline_points
    )

    points = np.vstack(registered_scans)
    count = export_ply(points, args.output)

    report["registration"] = {
        "method": "sequential_point_to_point_icp",
        "reference_scan": 0,
        "voxel_size_m": 0.25,
        "max_correspondence_distance_m": 0.5,
        "scans": registration_reports,
        "accepted_corrections": sum(
            item.get("accepted", False)
            and item.get("method") != "reference_scan"
            for item in registration_reports
        ),
    }
    report["total_points"] = count
    covered_fraction = float(np.mean(coverage_union))
    covered_area = total_surface_area * covered_fraction

    # Export colored surface samples for coverage visualization.
    coverage_cloud = o3d.geometry.PointCloud()
    coverage_cloud.points = o3d.utility.Vector3dVector(
        coverage_samples
    )

    colors = np.zeros((len(coverage_samples), 3))
    colors[coverage_union] = [0.1, 0.8, 0.2]   # Green: covered
    colors[~coverage_union] = [0.9, 0.1, 0.1]  # Red: uncovered

    coverage_cloud.colors = o3d.utility.Vector3dVector(colors)

    Path("output").mkdir(exist_ok=True)
    o3d.io.write_point_cloud(
        "output/coverage_samples.ply",
        coverage_cloud
    )

    report["coverage"] = {
        "total_surface_area_m2": total_surface_area,
        "estimated_covered_area_m2": covered_area,
        "surface_samples": int(len(coverage_samples)),
        "visible_surface_samples": int(np.count_nonzero(coverage_union)),
        "estimated_coverage_percent": 100.0 * covered_fraction,
        "method": "uniform_area_surface_sampling_with_ray_visibility",
    }

    report["output_ply"] = str(args.output)
    Path("output").mkdir(exist_ok=True)
    Path("output/run_report.json").write_text(json.dumps(report, indent=2))
    print(f"Exported {count:,} simulated sensor points to {args.output}")
    print("Run report: output/run_report.json")
    print("Reminder: this is the fixed-camera/LiDAR bring-up milestone, not the final autonomous system.")

if __name__ == "__main__":
    main()
