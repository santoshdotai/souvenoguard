# Phase 1 report: C++ core and synthetic harness

§9 says to run §8 after each phase and report before moving on. This is that report. **The results are synthetic only.** The error models come from `tiers.hpp` assumptions, not measured devices, so nothing here supports a 99% accuracy claim in the UI or marketing. Full tables: `validation/phase1_synthetic_gate99.md` (spec gate) and `validation/phase1_synthetic_gate999.md` (strict gate).

## What was run

- **Rooms:** 22 layouts × 5 seeds × tiers A/B/C, each in two modes. "Scan" has no reference. "Scan+verify" adds one laser measurement of ±1.5 mm on the longest wall. The layouts cover §8.2: small, large, corridor, L/U/T, trapezoid, a 1.5° near-square trap, chamfer, hexagon, cluttered office and kitchen, glass wall, column, 30 cm jog, low light, doors and windows.
- **Floors:** 10k, 50k and 1 lakh sq ft × 3 seeds. Each floor was zoned by the planner, scanned per zone with simulated VIO drift (scale and heading bias plus white noise), tied together with ArUco anchors and one laser shot between far anchors, and merged in one pose graph.
- **Stress runs** where the truth is worse than the solver believes: (a) every error term 2×, (b) only the systematic terms 2×.

## Results at the spec gate (99% confidence)

| | walls within tol | walls final | false-final walls | areas within tol | areas final | false-final areas |
|---|---|---|---|---|---|---|
| Tier A, scan | 100.0% | 86.0% | 0 | 90.8% | 0.0% | 0 |
| **Tier A, scan+verify** | **99.8%** | **96.9%** | **1 / 521** | **100.0%** | **86.2%** | **0** |
| Tier B, scan+verify | 98.8% | 56.8% | 0 | 96.0% | 29.7% | 0 |
| Tier C, scan+verify | 91.8% | 29.1% | 0 | 89.0% | 7.0% | 0 |
| Floors 10k–1 lakh sq ft | 100% (max 0.60% span error) | 100% | 0 | 100% | 100% | 0 |
| Stress: all noise 2× (A, scan+verify) | 98.6% | 48.7% | 0 | 97.1% | 15.4% | 0 |
| Stress: bias only 2× (A, scan) | 86.4% | 85.6% | **55** | 53.7% | 0% | 0 |

With the strict 99.9% gate, every nominal row has **0 false finals**, and Tier A with verification keeps 90.8% of walls and 72.5% of areas final.

**§8.4 status (synthetic):** Tier A with verification meets "≥ 99% of walls and 100% of areas within tolerance". The gate criterion of zero false finals holds only at the 99.9% gate. Tiers B and C do **not** meet the raw criterion, though the gate kept them safe (0 false finals). Large floors meet both.

Floor drift before optimisation (odometry only, at loop closure) was 0.8–2.1% of the distance walked, which matches the spec's 0.5–2%. After the anchor merge, the worst span error was 0.60%. Solve time for 1 lakh sq ft (15 zones, 24 anchors, 2,760 keyframes) is about 0.3 s single-threaded on this machine.

## Bugs the harness caught and fixed during Phase 1

1. **Wrong topology presented as final.** In the T-shaped room, a few outlier points inside a 3 m opening bridged two coplanar wall pieces. The extractor then returned a confident 9 × 3 m rectangle. Segments are now split at *density* gaps.
2. **Ceiling bias of 3–9 cm under noise.** RANSAC split the ceiling into parallel slabs and the outermost one was chosen. Coplanar horizontal slabs are now merged first.
3. **Fixed RANSAC band.** Point noise is now measured on the dominant plane. The band widens, and the systematic terms are inflated, when the device is noisier than its tier assumes.
4. **Moved-marker blind spot.** White-noise odometry absorbed a displaced marker. The pose graph now estimates per-session VIO scale and heading-bias rate, and adds a χ² significance test and an outlier-residual check.

## Before Phase 2: decisions needed

1. **Gate level:** keep the spec's 99% (small nonzero false-final rate) or use 99.9% (0 in these runs, lower yield). See `PHYSICS_NOTES.md` §1.
2. **Verification for area on every tier:** no area passed the gate without it on any tier (§4).
3. **Real ground-truth campaign:** the §8 real-world campaign is the only way to replace the placeholder error models. The bias-only stress run shows what happens if they are wrong.
4. **CamPlan schema:** the JSON `camplan` block is a best guess (walls, openings, ceiling, obstacles). Please share the actual CamPlan schema.

## Reproduce

```
cmake -S core -B core/build -DCMAKE_BUILD_TYPE=Release && cmake --build core/build -j
(cd core/build && ctest --output-on-failure)
core/build/mp_bench --seeds 5 --floor-seeds 3 --out bench_out                    # spec gate
core/build/mp_bench --seeds 5 --floor-seeds 3 --confidence 0.999 --out bench_out  # strict gate
```
