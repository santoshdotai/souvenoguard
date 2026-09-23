# souvenoguard — MeasurePro by Souveno

An offline indoor measurement app that turns a guided phone scan into a dimensioned floor plan. It covers a single room up to a full floor of 1,00,000 sq ft. Every number it shows carries a confidence value. Values below the confidence gate are never shown as final; the app asks for a rescan instead.

**Status: Phase 2 of 6 in progress (§9 delivery order).** Phase 1, the shared C++ geometry core and its synthetic test harness, is done. The Phase 2 iOS app (LiDAR iPhones) is written and compiled in CI, but it has not yet been run on a device. See [ios/README.md](ios/README.md) to run it.

> No accuracy claim is made anywhere yet. Synthetic results show the pipeline is self-consistent under *assumed* sensor error models. Real-world accuracy has to come from the §8 ground-truth campaign. See [docs/PHYSICS_NOTES.md](docs/PHYSICS_NOTES.md).

## Layout

| path | contents |
|---|---|
| `core/` | C++17 geometry core (Eigen only): plane extraction, floor-plan extraction, uncertainty and confidence gate, SE(2) pose graph, zone planner, multi-zone merge, validation, exports |
| `core/capi/` | Plain C API over the core, used by the iOS app (and later Android via JNI) |
| `ios/` | Phase 2 SwiftUI app: ARKit LiDAR capture, guided scan, verification, dimensioned plan, PDF/DXF/SVG/JSON export, Accuracy Test Mode |
| `docs/ARCHITECTURE.md` | module map mapped to spec sections |
| `docs/PHYSICS_NOTES.md` | where the spec and physics disagree, with evidence |
| `docs/PHASE1_REPORT.md` | §8-style results for Phase 1 (synthetic) |
| `docs/validation/` | full benchmark tables |

## Build and test

```
sudo apt-get install libeigen3-dev cmake g++   # or: brew install eigen cmake
cmake -S core -B core/build -DCMAKE_BUILD_TYPE=Release
cmake --build core/build -j
(cd core/build && ctest --output-on-failure)
core/build/mp_bench --seeds 5 --floor-seeds 3 --out bench_out
```

`mp_bench` writes `rooms.csv`, `floors.csv` and `summary.md`. The CSV format is also what the in-app Accuracy Test Mode will export.

## Using the core

```cpp
#include "measurepro/floorplan.hpp"
#include "measurepro/tiers.hpp"
#include "measurepro/export.hpp"

mp::FloorPlanExtractor ex(mp::extract_params_for_tier(mp::DeviceTier::A));
mp::PlanModel model;
mp::FloorPlan plan = ex.extract(cloud, &model);         // cloud: fused depth, metres, Z up
plan = ex.apply_verification(&model, wall_id, 4.213, 0.0015);  // one laser measurement
for (const auto& w : plan.walls)
  printf("wall %d: %.3f m +/- %.3f  %s\n", w.id, w.length, w.sigma,
         w.gate.is_final ? "final" : "RESCAN");
std::string json = mp::to_json(plan, "Flat 3B");
```
