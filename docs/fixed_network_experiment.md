# Fixed multi-height OS1 network experiment

## Result

The fixed network adds substantial **100 mm** surface coverage over the existing four-sensor baseline, but does not make OS1 suitable for the challenge's **3 mm** coverage requirement. The best prescribed layout was 8 low + 4 upper-wall + 4 ceiling units: **71.65% at 100 mm, 0.027% at 3 mm, and 18.95 mm point-to-surface RMS**. The aircraft-blind 20-unit optimizer scored slightly lower 100 mm coverage (**70.01%**) and lower 3 mm coverage (**0.0185%**), at a higher hardware estimate.

| Layout | Count | Points | 3 mm coverage | 100 mm coverage | Point RMS | Ray-visible surface | Surface seen by >1 sensor | PLY size | Sensor + mount estimate |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Existing four midpoints, OS1 Rev8 scalar-noise baseline | 4 | 51,488 | 0.0020% | 29.84% | 45.02 mm | 71.0%* | — | 0.62 MB | ~$74,000** |
| Four midpoint positions, experiment OS1 Gen 2 model | 4 | 42,648 | 0.0075% | 34.47% | 16.92 mm | 52.9% | 29.8% | 0.51 MB | $74,000 |
| 8 low perimeter | 8 | 111,063 | 0.0230% | 44.78% | 15.52 mm | 79.5% | 52.1% | 1.33 MB | $148,000 |
| 8 low + 4 upper wall | 12 | 142,748 | 0.0160% | 60.33% | 17.94 mm | 94.8% | 74.5% | 1.71 MB | $222,000 |
| 8 low + 4 upper + 4 ceiling | 16 | 209,545 | **0.0270%** | **71.65%** | 18.95 mm | 95.0% | 78.5% | 2.51 MB | $296,000 |
| 20 optimized on generic hangar volume | 20 | 227,265 | 0.0185% | 70.01% | 21.03 mm | 94.3% | 76.1% | 2.73 MB | $370,000 |

The “ray-visible surface” and overlap columns are simulator-side geometric diagnostics. They are **not** the scored point-cloud metrics. In particular, 95% ray visibility for the 16-unit network coexists with only 0.027% surface coverage at 3 mm. A visible point does not imply a sufficiently accurate or dense point-cloud sample.

The existing Rev8 baseline uses the original `main.py` path and 10 mm scalar range noise. Network experiments use the OS1 Gen 2 range-banded precision model below. Keep these separate when interpreting the comparison: the four-midpoint Gen 2 row is the apples-to-apples network baseline; the Rev8 row is the regression check that the existing LiDAR-only path remains available.

## Coverage by aircraft region

These are area-uniform surface samples from the offline evaluator, grouped by a PCA and normal heuristic. The mesh has no semantic face labels, so the region assignment is approximate: downward-facing faces are “underside”; the tail end is inferred from the high vertical fin; lateral outboard faces in the central span are “wings”; the forward end is “nose”; remaining faces are “fuselage.” These labels are evaluation-only and never used for planning.

Each cell below is `3 mm / 100 mm coverage`.

| Layout | Fuselage | Wings | Tail | Nose | Underside |
|---|---:|---:|---:|---:|---:|
| Existing Rev8 four-sensor baseline | 0.003% / 48.10% | 0.006% / 59.44% | 0.000% / 20.95% | 0.000% / 21.01% | 0.000% / 2.91% |
| Experiment four midpoint baseline | 0.013% / 63.0% | 0.020% / 63.5% | 0.000% / 11.4% | 0.000% / 13.5% | 0.000% / 4.8% |
| 8 low perimeter | 0.008% / 48.9% | 0.003% / 31.4% | 0.005% / 34.3% | 0.118% / 64.7% | 0.038% / 48.1% |
| 8 low + 4 upper | 0.011% / 67.8% | 0.006% / 53.6% | 0.005% / 73.5% | 0.059% / 85.1% | 0.023% / 49.4% |
| 8 low + 4 upper + 4 ceiling | 0.041% / 84.5% | 0.014% / 87.3% | 0.005% / 72.4% | 0.010% / 85.4% | 0.030% / 50.2% |
| Optimized 20, nominal calibration | 0.029% / 89.2% | 0.020% / 78.3% | 0.014% / 76.2% | 0.059% / 94.8% | 0.004% / 43.4% |

The underside remains the weakest 100 mm region even in the larger networks, at approximately 43–50%. The ceiling units increase top-side and fuselage detail, but fixed overhead views do not remove occlusion by the aircraft itself.

## Sensor model and uncertainty

The experiment uses the same OS1 ray-generation and raycast code as the existing simulator, with a separately configured OS1-128 Gen 2 / Rev D model. Ouster publishes 360° horizontal FOV, 45° vertical FOV, 128 channels, 2048 horizontal samples, and range precision of 0.7 cm at 0.3–1 m, 1 cm at 1–20 m, 2 cm at 20–50 m, and 5 cm above 50 m (1σ at 10% Lambertian reflectivity, 2048 × 10 Hz). Its 10% target range is specified as 45 m at greater than 90% detection probability. The experiment uses 45 m as its maximum range and models the tabulated precision as Gaussian range noise. [Ouster OS1 Gen 2 / Rev D datasheet](https://data.ouster.io/downloads/datasheets/datasheet-revd-v2p1-os1.pdf)

Horizontal sampling is 360°/2048 = 0.176°; the nominal vertical interval is 45°/127 = 0.354°. The datasheet also reports ±0.01° angular sampling accuracy. The simulator still spaces vertical channels uniformly and does not load an individual unit's calibrated beam-angle file. The 10% Lambertian surface assumption is conservative for some matte coatings but is not specified by the challenge. The datasheet's range-dependent precision is therefore a published value under a stated reflectivity/mode, not a universal measurement guarantee.

The Rev D datasheet gives the maximum-range detection probability, not a full detection curve. The simulation uses a smooth quadratic falloff to reach 90% at 45 m; this interpolation is a stated assumption. It does not model intensity-based dropout, incidence-angle effects, mixed pixels, multipath, or beam divergence.

Mounting and calibration errors are separate from range error. All values below are 1σ simulation assumptions, not manufacturer specifications:

| Profile | Physical mount position | Physical mount angle | Per-unit survey translation | Per-unit survey angle | Shared hangar datum translation | Shared datum angle |
|---|---:|---:|---:|---:|---:|---:|
| Nominal | 5 mm | 0.05° | 3 mm | 0.03° | 3 mm | 0.02° |
| Surveyed | 2 mm | 0.02° | 1 mm | 0.01° | 1 mm | 0.005° |
| Poor calibration | 10 mm | 0.15° | 10 mm | 0.10° | 10 mm | 0.05° |

On the optimized 20-unit layout, surveyed assumptions improve 3 mm coverage from 0.0185% to 0.0530% and reduce RMS from 21.03 mm to 13.36 mm. Poor calibration reduces 3 mm coverage to 0.0120%, 100 mm coverage to 66.12%, and raises RMS to 45.15 mm. This sensitivity shows that adding sensors without improving the shared coordinate survey does not solve the 3 mm problem.

## Placement and occlusion methodology

- All tests stage the aircraft once with seed 42. Each layout receives that same staged mesh and the same 200,000 offline surface samples.
- 8 low units are distributed around the perimeter at 2.44 m. Upper-wall units are near the corners at 20 m. Ceiling units are inside the eaves at 22 m.
- The 20-unit optimizer greedily selects fixed mounts and aim points against a uniform 9 × 9 × 7 grid from hangar bounds. It does not read the aircraft mesh. Its grid coverage objective is 100%; this generic volumetric objective did not translate into higher aircraft surface coverage than the prescribed 16-unit layout.
- During ray simulation, object and hangar meshes determine first-return occlusion. Offline sampled surface visibility is accumulated per sensor to quantify overlap. No visible-surface mask is given to the placement optimizer.
- The optimizer does not account for physical bracket interference, cable routes, or every hangar structural member when selecting mounts. Ray simulation does account for hangar mesh intersections after placement.

## Cost estimate

The reseller catalog lists an OS1-128 Gen 2 at **$18,000**. The per-sensor **$500 mount allowance** is an engineering estimate for a site-specific wall or ceiling bracket and anchors, not a sourced price. Costs below include only sensor plus this bracket allowance; they exclude structural steel, wiring/network infrastructure, power distribution, installation, calibration services, tax, and engineering. [OS1 reseller catalog](https://www.mybotshop.de/Datasheet/Ouster_Product_Catalog.pdf)

| Count | Sourced sensor estimate | Assumed brackets | Subtotal |
|---:|---:|---:|---:|
| 4 | $72,000 | $2,000 | $74,000 |
| 8 | $144,000 | $4,000 | $148,000 |
| 12 | $216,000 | $6,000 | $222,000 |
| 16 | $288,000 | $8,000 | $296,000 |
| 20 | $360,000 | $10,000 | $370,000 |

## Reproduction

```bash
.venv/bin/python run_fixed_network.py \
  --seed 42 \
  --score-samples 200000 \
  --visibility-samples 20000 \
  --output-dir output/fixed_network_seed42
```

The command writes per-layout PLY and JSON files and a `summary.json`. The existing LiDAR-only baseline remains available through `main.py`; the seed-42 regression PLY and score were also generated at `output/fixed_network_seed42/existing_baseline_rev8.ply` and `existing_baseline_rev8_score.json`.

The model remains approximate: uniform vertical channels, one static full revolution, no per-unit calibration file, and no range/intensity-dependent surface material model. The 3 mm scores should be read as this explicit synthetic model's result, not as a validated prediction of a real installation.
