import argparse
import json
import time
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
from simulation.staging import stage_object_on_hangar_floor
from pipeline.estimate import estimate_object_geometry
from pipeline.viewpoint_planner import select_next_viewpoint
from simulation.metrology import (
    AS1Spec,
    TrackerSpec,
    audit_tracker_line_of_sight,
    calibrate_tracker_stations,
    observed_cloud_line_of_sight,
    plan_as1_patches_from_cloud,
    simulate_as1_patch,
)


def load_mesh(path, name):
    mesh = trimesh.load_mesh(path, process=False)
    if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
        raise RuntimeError(f"{name} did not load as a non-empty triangle mesh: {path}")
    return mesh

def main():
    run_start = time.perf_counter()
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
    ap.add_argument("--metrology", choices=["none", "as1"], default="none")
    ap.add_argument("--tracker-config", default="config/tracker.yaml")
    ap.add_argument("--platform", choices=["mobile", "overhead", "hybrid"], default="hybrid")
    ap.add_argument("--max-as1-patches", type=int, default=48)
    args = ap.parse_args()

    rng = np.random.default_rng(args.seed)
    hangar = load_mesh(args.hangar, "Hangar")
    obj = load_mesh(args.object, "Object")

    # Simulator-only scene staging. The scan pipeline receives no placement
    # metadata; it must locate the object from sensor returns.
    obj, _staging_metadata = stage_object_on_hangar_floor(
        obj, hangar, rng
    )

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
        "warning": "Provisional sensor error model and incomplete autonomous search/collision simulation; not a final challenge-compliant configuration.",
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
        next_position, viewpoint_score = select_next_viewpoint(
            estimated_geometry,
            initial_points,
            camera_positions,
            hangar.bounds,
            vertical_fov_deg=spec.vertical_fov_deg,
            max_range_m=spec.max_range_m,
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
            "planner_heuristic": (
                viewpoint_score if args.mobile_sensor == "viewpoint" else None
            ),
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

    hybrid_report = None
    if args.metrology == "as1":
        tracker_cfg = yaml.safe_load(Path(args.tracker_config).read_text())
        as1_cfg = tracker_cfg["as1"]
        tracker_data = tracker_cfg["tracker"]
        as1_spec = AS1Spec(
            **as1_cfg["published"],
            **{key: value for key, value in as1_cfg["assumptions"].items()
               if key in AS1Spec.__dataclass_fields__},
        )
        tracker_spec = TrackerSpec(
            horizontal_fov_deg=tracker_data["assumptions"]["tracker_sweep_horizontal_deg"],
            vertical_fov_deg=tracker_data["assumptions"]["tracker_sweep_vertical_deg"],
            as1_full_accuracy_range_m=tracker_data["published"]["as1_full_accuracy_range_m"],
            tracker_measurement_rate_hz=tracker_data["published"]["tracker_measurement_rate_hz"],
            paired_system_accuracy_mpe_m=tracker_data["published"]["paired_as1_system_mpe_m"],
            **{key: value for key, value in tracker_data["assumptions"].items()
               if key in TrackerSpec.__dataclass_fields__},
        )
        stations, station_fit, _ = calibrate_tracker_stations(
            tracker_data["stations"], hangar.bounds, tracker_spec, rng,
            control_count=tracker_data["assumptions"]["control_point_count"],
        )
        candidates = plan_as1_patches_from_cloud(
            initial_points,
            estimated_center,
            spacing_m=as1_cfg["assumptions"]["patch_candidate_spacing_m"],
            max_patches=max(1, args.max_as1_patches),
        )

        # Platform reach envelopes are explicit engineering assumptions, not
        # product specifications. Floor reach uses a MiR250 + UR10e envelope;
        # overhead reach uses a custom gantry with 8 m vertical travel.
        platform_counts = {"mobile": 0, "overhead": 0, "hybrid": 0}
        reachable = []
        for patch in candidates:
            scan_origin = patch["center"] + patch["normal"] * as1_spec.nominal_standoff_m
            floor_reachable = 0.10 <= scan_origin[2] <= 1.8
            overhead_reachable = (
                abs(scan_origin[0]) <= 32.0 and abs(scan_origin[1]) <= 30.0
                and 2.5 <= scan_origin[2] <= 23.5
            )
            platform_counts["mobile"] += int(floor_reachable)
            platform_counts["overhead"] += int(overhead_reachable)
            platform_counts["hybrid"] += int(floor_reachable or overhead_reachable)
            if args.platform == "mobile" and floor_reachable:
                platform = "mobile"
            elif args.platform == "overhead" and overhead_reachable:
                platform = "overhead"
            elif args.platform == "hybrid" and (floor_reachable or overhead_reachable):
                platform = "overhead" if overhead_reachable and not floor_reachable else "mobile"
            else:
                continue
            reachable.append((patch, platform, scan_origin))

        scan_points_as1 = []
        scan_records = []
        truth_targets = []
        previous_station_id = None
        handoffs = []
        simulated_scanner_object_collisions = 0
        for patch_id, (patch, platform, scan_origin) in enumerate(reachable):
            # Simulator collision check only; the scan planner never receives
            # this result or queries the object mesh.
            if bool(obj.contains(np.asarray(scan_origin)[None, :])[0]):
                simulated_scanner_object_collisions += 1
                scan_records.append({"patch_id": patch_id, "status": "scanner_origin_collision"})
                continue
            visible_stations = []
            for station in stations:
                clear, distance = observed_cloud_line_of_sight(
                    station, scan_origin, initial_points, hangar, tracker_spec
                )
                if clear:
                    visible_stations.append((distance, station))
            if not visible_stations:
                scan_records.append({"patch_id": patch_id, "status": "no_tracker_visibility"})
                continue
            _, station = min(visible_stations, key=lambda item: item[0])
            truth_targets.append(scan_origin)
            if previous_station_id is not None and station["station_id"] != previous_station_id:
                handoffs.append({"from": previous_station_id, "to": station["station_id"], "patch_id": patch_id})
            previous_station_id = station["station_id"]
            patch_points, patch_report = simulate_as1_patch(
                obj, hangar, patch["center"], patch["normal"], patch["tangent"],
                station, as1_spec, tracker_spec, rng,
            )
            if len(patch_points):
                scan_points_as1.append(patch_points)
            scan_records.append({
                "patch_id": patch_id,
                "platform": platform,
                "station_id": station["station_id"],
                "estimated_scan_origin_m": scan_origin.tolist(),
                **patch_report,
            })

        visibility, station_distances = audit_tracker_line_of_sight(
            stations, truth_targets, hangar, obj, tracker_spec
        ) if truth_targets else (np.zeros((0, len(stations)), dtype=bool), np.empty((0, len(stations))))
        as1_points = np.vstack(scan_points_as1) if scan_points_as1 else np.empty((0, 3))
        if len(as1_points) == 0:
            raise RuntimeError("AS1 produced no points; inspect tracker visibility and planned patches.")
        # AS1 coordinates already use the surveyed hangar frame. Coarse LiDAR
        # returns are retained for planning only, never merged into this PLY.
        points = as1_points
        total_scan_time = sum(item.get("acquisition_time_s", 0.0) for item in scan_records)
        hybrid_report = {
            "architecture": "four fixed OS1 + mobile/overhead AS1 + multi-station AT960",
            "planning_inputs": "measured LiDAR points, estimated object geometry, hangar STL only",
            "platform_mode": args.platform,
            "reachability_assumptions": {
                "floor_mobile_endpoint_height_m": [0.10, 1.8],
                "floor_mobile_arm_reach_m": 1.3,
                "overhead_gantry_x_y_limits_m": [[-32, 32], [-30, 30]],
                "overhead_gantry_scan_height_m": [2.5, 23.5],
                "overhead_vertical_travel_m": 21.0,
                "note": "Assumed envelopes for route feasibility; actual CAD collision model is not yet represented.",
            },
            "candidate_patch_count": len(candidates),
            "reachable_patch_count_by_platform": platform_counts,
            "tracker_station_count": len(stations),
            "tracker_station_fit_offline": station_fit,
            "tracker_station_frame_registration_rms_m_offline": float(np.sqrt(np.mean([
                item["control_registration_rms_m_offline"] ** 2 for item in station_fit
            ]))),
            "tracker_visible_patch_count_offline": int(np.count_nonzero(np.any(visibility, axis=1))),
            "tracker_patch_visibility_rate_offline": float(np.mean(np.any(visibility, axis=1))) if len(visibility) else 0.0,
            "simulated_scanner_origin_object_collisions": simulated_scanner_object_collisions,
            "minimum_tracker_distance_m_offline": float(np.min(station_distances)) if station_distances.size else None,
            "station_handoffs": handoffs,
            "total_acquisition_time_s": total_scan_time,
            "estimated_total_time_s": total_scan_time + (len(reachable) * 12.0),
            "estimated_transit_time_assumption": "12 s per patch including repositioning; not measured",
            "estimated_point_count": int(len(points)),
            "estimated_point_array_bytes": int(points.nbytes),
            "as1_rays_cast": int(sum(item.get("rays", 0) for item in scan_records)),
            "tracker_station_handoff_count": len(handoffs),
            "handoff_overlap_verification": "not implemented; station changes are assignments, not verified dynamic handovers",
            "uncertainty_model": {
                "as1_sensor_accuracy_mpe_published": as1_spec.sensor_accuracy_mpe_m,
                "as1_feature_accuracy_interpretation": "published feature metric modeled as patch-shared bounded bias; separate bounded point repeatability term is a simulation assumption",
                "tracker_paired_system_accuracy_mpe_published": tracker_spec.paired_system_accuracy_mpe_m,
                "tracker_pose_measurement": "range-dependent AT960 angular MPE plus ADM MPE, bounded vector perturbation",
                "tracker_sweep_fov": "360 x 290 degree angular envelope is a simulation assumption; AT960 sources specify measurement volume and LOS behavior rather than camera-style FOV",
                "tracker_calibration_and_target_errors": "separate configurable bounded terms",
                "pose_orientation_error_assumption_deg": tracker_spec.unreported_pose_angle_mpe_deg,
            },
            "patches": scan_records,
            "cost_note": "Indicative capital cost requires separate vendor quotes; 8 AT960 stations plus overhead gantry are expensive. See architecture assessment in README.",
        }
        report["hybrid_metrology"] = hybrid_report
        registered_scans, registration_reports = [points], [{"method": "surveyed_tracker_frame", "accepted": True}]
    else:
        registered_scans, registration_reports = register_scans(all_pipeline_points)

    if args.metrology != "as1":
        points = np.vstack(registered_scans)
    count = export_ply(points, args.output)

    report["registration"] = {
        "method": "surveyed_tracker_frame_no_cloud_icp" if args.metrology == "as1" else "sequential_point_to_point_icp",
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

    # Export colored surface samples for coverage visualization. These are
    # evaluation-only oracle samples and are not part of the submitted scan.
    coverage_cloud = o3d.geometry.PointCloud()
    coverage_cloud.points = o3d.utility.Vector3dVector(
        coverage_samples
    )

    colors = np.zeros((len(coverage_samples), 3))
    colors[coverage_union] = [0.1, 0.8, 0.2]   # Green: covered
    colors[~coverage_union] = [0.9, 0.1, 0.1]  # Red: uncovered

    coverage_cloud.colors = o3d.utility.Vector3dVector(colors)

    output_dir = Path(args.output).parent
    output_dir.mkdir(parents=True, exist_ok=True)
    o3d.io.write_point_cloud(
        str(output_dir / "coverage_samples.ply"),
        coverage_cloud
    )

    report["coverage"] = {
        "total_surface_area_m2": total_surface_area,
        "estimated_covered_area_m2": covered_area,
        "surface_samples": int(len(coverage_samples)),
        "visible_surface_samples": int(np.count_nonzero(coverage_union)),
        "estimated_coverage_percent": 100.0 * covered_fraction,
        "method": "uniform_area_surface_sampling_with_ray_visibility",
        "metric_note": (
            "Simulator-side visibility estimate against ground-truth mesh; "
            "not the judges' 3 mm coverage score of the exported PLY."
        ),
    }

    report["output_ply"] = str(args.output)
    report["wallclock_runtime_seconds"] = float(time.perf_counter() - run_start)
    report_path = output_dir / "run_report.json"
    report_path.write_text(json.dumps(report, indent=2))
    print(f"Exported {count:,} simulated sensor points to {args.output}")
    print(f"Run report: {report_path}")
    if args.metrology == "as1":
        print("Hybrid pilot complete; see hybrid_metrology and offline score reports for its limits.")
    else:
        print("Reminder: this is the fixed-camera/LiDAR bring-up milestone, not the final autonomous system.")

if __name__ == "__main__":
    main()
