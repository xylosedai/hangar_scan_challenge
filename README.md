# Hangar Scan Challenge prototype

This repository is a simulation prototype for the GreyMatter Robotics Hangar Scan Challenge. It generates a stitched PLY from simulated Ouster OS1-128 LiDAR returns, with an optional AS1/AT960 metrology stage. The sample aircraft is supplied only as simulator ground truth; operational patch planning consumes measured points and estimated geometry.

## Run locally

Use Python 3.11 or 3.12. Install the packages in `requirements.txt` in a virtual environment, then run:

```bash
python main.py \
  --hangar assets/Hangar_model.stl \
  --object assets/b787_10.stl \
  --config config/sensors.yaml \
  --seed 42 \
  --layout corners \
  --mobile-sensor viewpoint \
  --output output/scan.ply
```

The run writes `scan.ply`, `run_report.json`, and the optional `coverage_samples.ply` visualization next to the selected output PLY. The scan PLY contains only simulated sensor returns. The coverage visualization contains ground-truth surface samples and is an evaluation artifact; do not submit it as the scan.

To run the optional, patch-capped AS1/AT960 pilot:

```bash
python main.py \
  --hangar assets/Hangar_model.stl --object assets/b787_10.stl \
  --config config/sensors.yaml --tracker-config config/tracker.yaml \
  --seed 42 --mobile-sensor none --metrology as1 --platform hybrid \
  --max-as1-patches 48 --output output/hybrid/scan.ply
```

This prototype includes a tracker station visibility and station-frame calibration model, and synthesizes AS1 line scans from rays. It does not yet simulate a moving target handoff between AT960 stations or solid CAD swept-volume collision checking. See [the architecture assessment](docs/hybrid_architecture.md) for hardware assumptions, the pilot score, limitations, cost estimates, and the recommended next step.

To compare the fixed multi-height OS1 sensor network layouts (including the existing four-sensor midpoint layout), run:

```bash
python run_fixed_network.py --seed 42 --output-dir output/fixed_network_seed42
```

This experiment pins a Gen 2 OS1 range-precision table and separately perturbs mount, sensor calibration, and hangar-frame registration. The 20-unit layout optimizer uses a uniform hangar-volume grid only. Aircraft mesh use is limited to sensor ray simulation and offline scoring. Results and regional score breakdown are described in [the fixed-network report](docs/fixed_network_experiment.md).

To launch the upload interface locally:

```bash
python app.py
```

The Gradio interface accepts an object STL, runs the same local pipeline, and offers the PLY and JSON report for download. The simulator uses the hangar asset bundled in this repository.

## Implementation boundary

`simulation/` loads the object STL and hangar mesh to stage the sample test, synthesize ray returns, and calculate an offline visibility estimate. `pipeline/` receives sensor-frame returns and noisy estimated sensor poses; it does not load or inspect the object STL. Keep object geometry out of pipeline planning and reconstruction code. At test time the object STL is simulator ground truth, not a permissible system input.

The current scan sequence uses four fixed sensor poses and optionally one mobile sensor. `viewpoint` bins measured returns onto six faces of an estimated oriented bounding box, then selects a reachable candidate with high estimated support on under-sampled faces while accounting for range and vertical FOV. Its score is an ordinal heuristic, not a prediction of real coverage gain. `rail` takes three additional stops along a conceptual ceiling rail; `none` disables the mobile scan. Object staging samples feasible floor positions and yaw angles, rejecting placements whose bounding box crosses conservative hangar bounds. A large object such as the supplied 787 naturally has a much smaller feasible placement region than a small part. This is simulator test staging, not an autonomous search implementation for arbitrary layouts.

## Current prototype status

Implemented: accelerated triangle-mesh raycasting, range noise, noisy pose estimates, point-cloud-derived object bounds, a point-cloud-driven additional viewpoint, sequential ICP refinement, optional configurable AS1 scan patches, AT960 station visibility/frame calibration, PLY output, JSON run reports, an offline 3 mm/100 mm evaluator, and a Gradio upload/download interface.

Known challenge gaps: the sensor noise and pose-error values are provisional; the simulated beam pattern uses uniform angular spacing rather than the exact per-unit calibration; localization is represented by synthetic pose perturbation rather than a modeled SLAM/fiducial/odometry system; the fixed scan arrangement and staging-based planner do not search arbitrary unknown layouts; robot/platform motion and real product models are not simulated; collision detection and collision logging are absent; and there is no complete commercial-hardware BOM/PDF, cost justification, or shareable deployed link. These omissions mean this repository is not yet a complete rules-compliant submission.

`coverage.estimated_coverage_percent` in the JSON report is an offline, simulator-side visibility estimate from uniform ground-truth surface samples with a 50 mm ray-hit tolerance. It is not the judges' score, which measures whether exported point-cloud points lie within 3 mm of the object surface. Use it to compare visibility layouts only, not to claim scored coverage. The exported point coordinates include simulated range noise and pose error.

## Offline score evaluation

After a seeded simulation, run the separate evaluator with the same seed to reproduce simulator staging:

```bash
python evaluate_scan.py \
  --hangar assets/Hangar_model.stl \
  --object assets/b787_10.stl \
  --scan output/scan.ply \
  --seed 42 \
  --samples 200000 \
  --output output/scoring_report.json
```

This evaluator is explicitly offline and uses the object STL as ground truth. It does not feed geometry to `main.py`, the planner, or scan reconstruction. It reports nearest-surface point error, RMS over points at most 100 mm from the surface, points excluded beyond 100 mm, and Monte Carlo surface coverage within both 3 mm and 100 mm of the exported cloud. The surface coverage is sampled, not an exact exhaustive mesh integral; increase `--samples` to reduce sampling uncertainty.

## Sensor configuration

`config/sensors.yaml` records the selected product family, simulated scan settings, and provisional error assumptions. The OS1 Rev8 product catalog and product page are linked in that file. Validate the selected exact SKU's specifications and replace the provisional noise/localization values with a defensible measured model before submission. The current configuration uses four fixed units and one reused mobile unit (five distinct perception sensors total, within the 20-sensor limit).

## Reproducibility and checks

Runs use the supplied `--seed` for staging, surface sampling, range noise, and pose perturbation. Run the lightweight checks with:

```bash
python -m unittest discover -s tests -v
```

For a repeatable comparison, keep the Python/package versions, input assets, configuration, CLI arguments, and seed fixed. Open3D/Trimesh version differences may affect floating-point raycasting and registration results.
