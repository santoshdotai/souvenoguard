# MeasurePro core — architecture

Phase 1 (§9.1) is the shared C++17 geometry core and its synthetic test harness. The only dependency is Eigen 3. There is no network access and no platform code. The iOS and Android apps (Phases 2 and 4) will link this library.

```
core/
  include/measurepro/   public headers
  src/                  implementation
  tests/                unit tests (ctest, dependency-free harness)
  tools/mp_bench.cpp    synthetic §8 validation runner
```

## Modules

| header | spec | what it does |
|---|---|---|
| `types.hpp` | — | Frame convention (metres, Z up, gravity-aligned), point cloud with optional semantic labels, polygon helpers |
| `gate.hpp` | §0.2, §3.10 | Tolerance rule `max(1% of span, 2 cm)` and 1% area; confidence P(\|err\| ≤ tol) under N(bias, σ); the final/rescan decision |
| `plane_fit.hpp` | §3.7 | Sequential RANSAC using locally sampled triples, then PCA refinement |
| `floorplan.hpp` | §3.6–3.10, §2.6 | Room pipeline: noise-adaptive planes → floor/ceiling (slab merge) → wall lines with covariance → segments split at density gaps → corner linking into rings (outer boundary + obstacles) → Manhattan snap with a statistical test → doors, windows and coverage → Monte-Carlo uncertainty → gate. `apply_verification()` re-estimates scale from a single laser or tape measurement and rejects inconsistent ones |
| `tiers.hpp` | §4 | Device tiers A/B/C and their **assumed** error models (to be replaced by §8 calibration) |
| `pose_graph.hpp` | §3.5 | SE(2) + point-landmark pose graph: prior, between, drift-calibrated odometry, point observation, and range factors. Levenberg–Marquardt on sparse normal equations (Eigen SimplicialLDLT), Huber kernel, joint marginal covariances. Stands in for Ceres/GTSAM so the core has no heavy dependencies |
| `zones.hpp` | §5 | Zone planner: single zone ≤ 5,000 sq ft, otherwise a grid of 5–10k sq ft zones with 12% overlap and anchor markers at the junctions |
| `floor_merge.hpp` | §5 | Zone bundles (text format for offline hand-off between sessions and phones) merged into one global graph through shared anchors, with optional UWB or laser ranges. Reports per-zone drift, the χ² consistency test, the outlier check, per-span and area σ, and gates |
| `validation.hpp` | §8 | Accuracy Test Mode backend: compare with ground truth, count false finals, write the CSV report |
| `export.hpp` | §1 | JSON (MeasurePro schema plus a CamPlan-style block), SVG plan (non-final walls in red, marked RESCAN), DXF R12 |
| `synthetic.hpp` | §8.6 | Room generator (22 layouts: rect, L/U/T, trapezoid, 1.5° trap, chamfer, hexagon, cluttered, glass, column, jog, low light…) and a large-floor simulator (VIO drift with scale and heading bias, marker, corner and loop observations) |

## Data flow (room)

```
PointCloud (fused depth, Z-up, optional labels)
  └─ FloorPlanExtractor::build ──> PlanModel (lines + covariances, rings, openings, coverage)
        └─ evaluate ──> FloorPlan (walls ± σ, area ± σ, ceiling ± σ, gate per value, warnings)
        └─ apply_verification(wall, laser) ──> FloorPlan (new scale and scale σ)
  └─ to_json / to_svg / to_dxf
```

## Data flow (floor)

```
per zone scan ──> ZoneBundle (keyframe odometry, marker/corner observations, loop closures)
   write_bundle / read_bundle  (move between phones offline: file share or QR chunks)
FloorMerger(add_bundle × N, add_range) ──> MergeResult (anchors, outline, spans ± σ, area ± σ, drift, χ²)
```

## Not in Phase 1 (by design, per §9)

- iOS app (ARKit / RoomPlan capture, AR overlay, SQLite, PDF). Phase 2.
- ArUco/ChArUco detection (OpenCV), place recognition, and the segmentation model. The core **consumes** their outputs (marker poses, loop closures, labels) but does not produce them.
- Android Tier B/C (Phase 4), BLE laser, UWB, Wi-Fi RTT (Phase 5).
- A C API / JNI / Swift bridging header over the C++ classes (first task of Phase 2).
- Gallery single-photo mode (Tier C).
