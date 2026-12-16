---
title: Hangar Scan Challenge
sdk: docker
app_port: 7860
---

# Hangar Scan Challenge

An autonomous system, in simulation, that finds an unknown object in the hangar, scans it and writes one
stitched PLY. Platforms: 4 Clearpath Husky A300 rovers with FARO Focus Premium scanners and Ouster OS1-32
lidars, and 8 FARO Focus Premium scanners fixed head-down under the roof on stock extension columns
(16 perception sensors). Nothing moves overhead.

## Run it

Python 3.11 or newer, about 8 GB of RAM and 20 GB of free disk for a large object.

```bash
pip install -r requirements.txt
python run_mission.py --object assets/b787_10.stl --output output/scan.ply
python app.py        # web interface on http://localhost:7860
```

Outputs next to the PLY: `run_report.json`, `mission.log` and `replay.html` (3D replay; open in a browser,
needs internet access for the three.js library). The web interface shows the same replay on the page.

Score a result (evaluation only, reads the object STL):

```bash
python evaluate_ply.py --object assets/b787_10.stl --scan output/scan.ply --seed 42
python -m pytest -q
```

## Layout

| Path | Contents |
|---|---|
| `run_mission.py` | Mission: discovery, station loop, rover motion commands |
| `pipeline/` | Planning, localisation, pose solving, merging. Never sees the object mesh or true poses |
| `simulation/world.py` | The only holder of the object mesh: sensor models and collision oracle |
| `simulation/plant.py` | The true robot poses: actuators, odometry, contact detection |
| `config/system.yaml` | Sensor and platform configuration, with datasheet links |
| `replay/` | Builds the 3D replay page |
| `assets/urdf/` | URDF files (links, joints, meshes) the replay builds the robots from; `tools/build_urdf.py` writes them |
| `docs/BOM_and_writeup.pdf` | Hardware bill of materials and system write-up |

## Third-party models

Husky A300 and OS1 meshes are from [clearpath_common](https://github.com/clearpathrobotics/clearpath_common),
Ewellix lift meshes from [ewellix_lift_common](https://github.com/clearpathrobotics/ewellix_lift_common)
(BSD-3-Clause, licences alongside the files). The FARO, overhead-mount and bracket models were made for this project by
`tools/build_models.py`.
