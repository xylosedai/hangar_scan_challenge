# OS1 + AS1 / AT960 hybrid feasibility

## Recommendation

Use fixed Ouster OS1 units to discover the aircraft and create a coarse planning cloud, then use one Hexagon AS1 on a tracked, repositionable scanning head. For an aircraft, a floor AMR alone cannot reach the upper fuselage and a short arm cannot scan a 60 m structure. A practical coverage-focused arrangement is a floor AMR for low and underside access plus an overhead bridge/gantry carrying the AS1 for the top and upper sides. Keep the AT960 stations surveyed into one hangar frame and let each station serve only where its line of sight is clear and the tracked target is within the AS1 full-accuracy range. Four OS1s + one AS1 + eight AT960s is 13 distinct perception sensors by the challenge's one-product-per-sensor counting rule, below the 20 sensor cap.

This is the strongest architecture of the three considered, but it is not yet a validated full coverage solution. The 48-patch pilot is intentionally capped and demonstrates tracking and scan synthesis, not full scan coverage. Multi-tracker handoff while a target is moving needs confirmation with Hexagon software/API support; station frame registration alone does not prove that a live target can be handed off without interruption.

## Product facts and simulation assumptions

| Item | Published specification | Model treatment |
|---|---|---|
| Ouster OS1 | Rev8 OS1 90 m at 10% target; current OS1 product family lists 45° long-range vertical FOV and up to 10.4 M points/s for 128 channels. | Long-range discovery sensor only. The starter's 10 mm range noise and 5 mm / 0.1° pose errors remain provisional assumptions, not Ouster accuracy claims. [Ouster OS1](https://ouster.com/products/hardware/os1-lidar-sensor) |
| Hexagon AS1 | 165 ± 50 mm standoff, 150 mm line width, 300 Hz, max 4,000 points/line, 1.2 M points/s, 0.027 mm minimum spacing, 0.013 mm sensor feature accuracy. | 3 mm output grid is a scan-program setting. Published feature accuracy is represented as a patch-shared bounded bias; a separate bounded 13 μm point-repeatability term is explicitly a simulation assumption. No Gaussian noise is inferred from the feature accuracy. [AS1 product page](https://hexagon.com/products/absolute-scanner-as1), [specification sheet](https://www.metrica.gr/wp-content/uploads/Hexagon_MI_Arm_AS1_RA8.3_Datasheet_A4_en.pdf) |
| AT960 | AS1 + AP21 system claim: within 50 μm over a 60 m diameter volume / up to 30 m from tracker; AT960 records up to 1 kHz. Tracker datasheet gives angular MPE ±(15 μm + 6 μm/m) and ADM MPE ±10 μm. | Pose perturbations use the distance-dependent AT960 component MPE, separately from station-frame calibration and scanner/target extrinsic assumptions. The 360° × 290° sweep envelope is a simulation assumption, not a camera-like published FOV. [Hexagon AS1](https://hexagon.com/products/absolute-scanner-as1), [AT960 datasheet](https://hexagon.com/-/media/project/one-web/master-site/mi/products-mi/leica-absolute-tracker-at960/hexagon-mi-at960-datasheet-a4_en.pdf), [AT960 speed](https://hexagon.com/products/product-groups/measurement-inspection-hardware/laser-tracker-systems/about-laser-trackers/absolute-tracker-speed) |
| Mobile base and arm | MiR250: 250 kg payload, up to 2 m/s; UR10e: 1.3 m reach, 12.5 kg payload, ±0.05 mm repeatability. | The planner uses endpoint height envelopes, not vendor robot models. It does not yet simulate UR10e joint states or solid-body swept-volume collisions. [MiR250 specs](https://shelley.com/wp-content/uploads/2024/07/MiR250-Specifications-2.81.pdf), [UR10e datasheet](https://www.universal-robots.com/media/1807466/ur10e-e-series-datasheets-web.pdf) |

### AT960 visibility and handoff

Tracker visibility is line of sight plus range and angular envelope. It is not equivalent to putting a camera at each station. An AT960 target is on the scanner head (AP21 6DoF reference); the station sees that target, not the aircraft surface directly. The simulator has eight configurable upper/lower stations around the work volume and registers each station frame from common surveyed-control assumptions. It records station changes as handoffs and calculates visibility against the truth mesh only in the offline audit.

An earlier truth-side sampled audit for the seed-42 staged 787 found approximately 39% scanner-position visibility from one central station, 64% from four side stations, and about 82% from eight stations placed near the object on two height bands. These figures are scenario feasibility diagnostics, not planner inputs or guaranteed coverage. The current run report gives visibility for the actual planned candidate poses. Multiple stations should overlap their coverage; a shared control network is required to register station frames. Confirm supported multi-tracker target handoff and common-frame workflow with Hexagon before treating eight AT960s as an integrable product system.

### Is the Creaform HandySCAN BLACK Elite deployable?

Technically, yes as a manually operated scanner or as a robot-mounted device; operationally, it is a poor fit for this challenge as the only detail scanner. Published working distance is about 200–450 mm, scanner mass is about 0.94 kg, advertised accuracy is 0.025 mm, and volumetric accuracy degrades with measurement volume. The operator must keep the scanner close, maintain sight of the surface, and place/maintain reflective targets. A human cannot provide a fully autonomous run. Robot integration is commercially available, but needs a robot, calibrated hand-eye transform, target management and collision-safe reach. A floor arm has roughly 1.3 m reach and cannot access the aircraft top; putting it on an overhead gantry recreates the gantry and tracking problems while adding Creaform's shorter untracked volume. It is a plausible lower-cost alternative for accessible subassemblies, not a practical full-aircraft substitute for the AT960 + AS1 tracking arrangement. [HandySCAN specifications](https://www.creaform3d.com/products/portable-3d-scanners/portable-3d-scanner-handyscan-3d/technical-specifications), [automation kit](https://www.creaform3d.com/sites/default/files/assets/brochures/files/Automation%20Kit_Brochure_EN_HQ_20240412.pdf) |

## Architecture comparison

| Architecture | 3 mm / 100 mm coverage | Error and registration | Time / compute | Reachability and cost |
|---|---|---|---|---|
| OS1 LiDAR only | Poor at 3 mm because range resolution and pose uncertainty dominate; a saved starter seed-42 scan scored 0.001% at 3 mm, 27.858% at 100 mm, and 50.2 mm point-to-surface RMS. | Centimeter-class range/pose effects; multi-view ICP can drift. | Fast acquisition; moderate raycast/ICP compute. | Four fixed OS1s are straightforward; roughly $18k each is a reseller estimate. Cannot see deeply into occlusions. |
| OS1 + mobile AS1 + AT960 | Highest plausible accuracy; coverage depends on dense paths, not the scanner's maximum point rate. The pilot scores below are patch-capped and not representative of a complete route. | AT960 provides a common tracked frame, avoiding unconstrained ICP for each close scan. Station calibration and handoff errors remain. | AS1 raw data can reach 1.2 M points/s; actual 3 mm sampling rate for 150 mm line is about 15k points/s. Compute is manageable with voxelized planning and chunked raycasting; full dense output requires memory/storage planning. | Best low-side access, limited by arm reach. One AT960 + AS1 is a costly premium pair; estimates are quote-dependent. |
| Multiple fixed close-range scanners | Not feasible for unknown aircraft placement and pose: 165 mm standoff means each scanner needs to be mounted on a platform that approaches the surface. A fixed sensor bank cannot satisfy the standoff around a variable object and hidden surfaces. | Each scanner needs independent calibration and overlap registration; multiple fixed frames add alignment burden. | Low route time only if the object is conveniently placed; still severe occlusion. | A dense field of AS1s would exceed the 20-sensor cap and cost more than moving one scanner. Fixed close-range scanners are not recommended. |

The recommended hybrid adds an overhead gantry because a mobile arm alone does not reach high surfaces. The current simulator uses declared reach envelopes to count route candidates; collision-free swept volumes are not yet established. The final system needs CAD/URDF models and collision checks for the AMR, arm, gantry, cables, and scanner. The object is never used by the operational planner; mesh intersections are simulator collision checks only.

## Pilot result (seed 42, 48 candidate patch cap)

| Metric | Result |
|---|---:|
| AS1 points in PLY | 34,580 |
| Sampled surface coverage within 3 mm | 0.010% (20 / 200,000) |
| Sampled surface coverage within 100 mm | 0.089% (178 / 200,000) |
| Point-to-surface RMS, points within 100 mm | 0.941 mm |
| Simulated scanner-origin/object collisions rejected | 12 |
| Tracker stations configured | 8 |
| Truth-side visible planned targets | 100% (27 / 27) |
| Candidate outcomes | 27 scanned, 12 scanner-origin collisions rejected, 3 without tracker line of sight |
| Planned station changes | 24; dynamic overlap/handoff is not validated |
| Station-frame control registration RMS | 2.25 mm (offline simulated calibration) |
| AS1 acquisition time represented by patch scans | 4.59 s |
| Pilot time including assumed 12 s per reachable patch | 509 s (8.5 min); planning assumption, not measured robot transit |
| Full scan time | Not measured; the pilot is intentionally patch-capped. |
| Point array memory | 0.83 MB at float64 XYZ, excluding ray buffers and library overhead |
| Wall time in this local run | 1.96 s for scan synthesis; host hardware not benchmarked |

The point accuracy is promising, but sparse patches fail the coverage objective by orders of magnitude. At 3 mm spacing, a complete scan needs continuous overlapping sweeps; repeatedly repositioning over isolated 150 × 150 mm patches wastes time. The 2.25 mm station-control frame RMS is itself close to the challenge's 3 mm tolerance and must be improved with a surveyed network and a validated calibration workflow. The next engineering step should replace isolated patches with continuous strip trajectories generated from the observed cloud and verified by simulated sensor returns, then run an uncapped or representative long-path benchmark. Do not infer a full-scan duration from this pilot's 12 s/patch transit heuristic.

The offline evaluator reports both 3 mm and 100 mm coverage. It evaluates the PLY against the staged truth mesh and is never imported by route planning. The 100 mm figure is a diagnostic; the challenge's actual surface coverage threshold is 3 mm.

## Indicative hardware budget

These are planning estimates, not vendor quotes; used/new condition, region, software, AP21 target, tripod, control network, and licenses materially change totals.

| Hardware | Estimate | Cost note |
|---|---:|---|
| 4 × Ouster OS1-128 | ~$72k at ~$18k each | Retain only as coarse discovery/map sensors. |
| 1 × AS1 | ~€31k scanner-only listing | Premium cost buys short-range detail and high-rate line acquisition; tracker is separate. [Listing](https://topotronix.com/en/product/ar867152) |
| 8 × AT960 | ~$1.12M at ~$140k each used-market estimate | Largest cost. Multiple stations are only justified if one-station blind regions are unacceptable; validate quote and handoff before purchase. [Listing search](https://www.exactmetrology.com/shop/?product_count=36&product_orderby=name&product_view=list) |
| 1 × AP21 + scanner controller/software | Quote required | Required for AS1 6DoF tracking with AT960; not included in the AT960 estimate. |
| MiR250 + UR10e | ~$110k combined estimate | AMR plus actual reach/payload model; excludes custom top module and safety engineering. [MiR estimate](https://physicalailab.io/en/mir250-price-mir600-mir1350-list-prices/), [UR10e listing](https://www.electromate.com/ur10e-robot/) |
| Custom overhead bridge, telescoping axis, mounts, survey monuments | ~$250k–$750k tentative | Must cover hangar envelope with safe load ratings and cable management; structural engineering quote required. |

The eight-tracker design is technically plausible only as a high-budget system. A lower-cost pilot should use one AT960/AS1, survey stations and relocate the tracker between static scan zones; this sacrifices continuous target tracking during relocation and requires explicit reacquisition/re-registration. It is not equivalent to the autonomous multi-station handoff model.

## Reproducibility

```bash
.venv/bin/python main.py \
  --hangar assets/Hangar_model.stl --object assets/b787_10.stl \
  --config config/sensors.yaml --tracker-config config/tracker.yaml \
  --seed 42 --mobile-sensor none --metrology as1 --platform hybrid \
  --max-as1-patches 48 --output output/hybrid_seed42/scan.ply

.venv/bin/python evaluate_scan.py \
  --hangar assets/Hangar_model.stl --object assets/b787_10.stl \
  --seed 42 --scan output/hybrid_seed42/scan.ply \
  --output output/hybrid_seed42/offline_score.json
```
