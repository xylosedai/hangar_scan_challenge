# Hangar Scan Challenge — starter prototype

This is the first engineering milestone: load the hangar and sample aircraft meshes, simulate four fixed pinhole depth cameras, generate noisy sensor returns, and export a merged PLY.

## Important boundary

- `simulation/` is the **truth side**. It may load the object STL and raycast against it to create simulated measurements.
- `pipeline/` receives only measured points and estimated sensor poses. It does not import, open, or inspect the object STL.
- The aircraft is centered in X/Y and placed on the hangar floor for this first development run. Object search, randomized pose, realistic product selection, mobile scanning, robust collision checking, registration, and the web UI are not implemented yet.

This is a deliberately small first milestone, not a claim that the complete challenge is solved.

## Requirements

Use Python 3.11 or 3.12 in a virtual environment. Open3D and some geometry dependencies may not yet support every Python release equally well.

Ubuntu/Debian:

```bash
sudo apt update
sudo apt install -y python3-venv python3-dev build-essential libspatialindex-dev
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```

## Files

Copy the supplied challenge assets into `assets/`:

```text
assets/Hangar_model.stl
assets/b787_10.stl
```

The supplied `scan.ply` is a reference output only; this prototype does not use it as input.

## Run

```bash
python main.py --hangar assets/Hangar_model.stl --object assets/b787_10.stl
```

Output:

```text
output/scan.ply
output/run_report.json
```

The PLY contains only simulated sensor returns. The report records sensor settings, hit counts, and estimated pose perturbations.

## First prototype sensor model

The four cameras currently use provisional parameters (90° horizontal FOV, 60° vertical FOV, 64×48 rays, 70 m maximum range, 10 mm range noise). These are placeholders for software bring-up, **not yet a selected commercial product or a compliant final sensor configuration**. We will replace them with a real product and datasheet-backed values before submission.

## Known limitations

1. The sample aircraft is centered and not randomized yet.
2. The cameras are fixed and have coarse angular sampling.
3. The initial ray model is a simplified depth camera, not a complete optical simulation.
4. The first version does not yet implement object search, occlusion-aware multi-view planning, robot motion, or full Rule 17 collision auditing.
5. Registration is not needed for this first run because sensor poses are known by the simulator; the simulator converts each hit to sensor coordinates, and the pipeline reconstructs world points using only noisy pose estimates. We will add registration as the next milestone.
6. If ray queries fail because no spatial index is installed, check that `rtree` installed successfully.

## Rule-compliance design

The simulator's raycaster is allowed to use the object mesh to synthesize sensor measurements. The pipeline must not use object mesh vertices, faces, bounds, normals, or transforms. Keep that separation intact as the project grows.
