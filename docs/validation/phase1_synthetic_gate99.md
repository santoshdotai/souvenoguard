# MeasurePro core — synthetic validation (§8, synthetic only)

Accuracy definition: linear error <= max(1% of span, 2 cm); area error <= 1%. A value is *final* only if its propagated confidence of being within tolerance is >= 99.00% (sigma inflation 1.00x).

**Synthetic data only.** Noise models come from `tiers.hpp` assumptions; the simulator and the solver share them (except in the stress rows). These numbers show the pipeline and the gate are self-consistent. They are not a real-world accuracy result, and they do not support any 99% claim.

Rooms: 22 layouts x 5 seeds per tier. Floors: 10k / 50k / 1 lakh sq ft x 3 seeds.

## Summary

| suite | tier | mode | spaces | plan ok | topology ok | walls | walls within tol | walls final | **false-final walls** | areas within tol | areas final | **false-final areas** | ceilings final | **false-final ceilings** | max wall err | max final-wall err |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rooms | A (LiDAR) | scan | 110 | 109 | 109 | 521 | 100.0% | 86.0% | **0** | 90.8% | 0.0% | **0** | 95.4% | **0** | 3.73% | 3.73% |
| rooms | A (LiDAR) | scan+verify | 110 | 109 | 109 | 521 | 99.8% | 96.9% | **1** | 100.0% | 86.2% | **0** | 100.0% | **0** | 3.70% | 3.70% |
| rooms | B (ToF/ARCore depth) | scan | 110 | 101 | 101 | 481 | 91.1% | 0.0% | **0** | 69.3% | 0.0% | **0** | 0.0% | **0** | 4.30% | 0.00% |
| rooms | B (ToF/ARCore depth) | scan+verify | 110 | 101 | 101 | 481 | 98.8% | 56.8% | **0** | 96.0% | 29.7% | **0** | 74.3% | **0** | 4.72% | 0.60% |
| rooms | C (no depth, VIO + scale ref) | scan | 110 | 100 | 100 | 475 | 68.2% | 0.0% | **0** | 44.0% | 0.0% | **0** | 0.0% | **0** | 3.58% | 0.00% |
| rooms | C (no depth, VIO + scale ref) | scan+verify | 110 | 100 | 100 | 475 | 91.8% | 29.1% | **0** | 89.0% | 7.0% | **0** | 0.0% | **0** | 3.97% | 0.87% |
| stress: all true noise 2x model | A (LiDAR) | scan | 110 | 104 | 104 | 493 | 85.8% | 0.0% | **0** | 52.9% | 0.0% | **0** | 0.0% | **0** | 5.04% | 0.00% |
| stress: all true noise 2x model | A (LiDAR) | scan+verify | 110 | 104 | 104 | 493 | 98.6% | 48.7% | **0** | 97.1% | 15.4% | **0** | 23.1% | **0** | 5.20% | 0.84% |
| stress: all true noise 2x model | B (ToF/ARCore depth) | scan | 110 | 103 | 100 | 487 | 65.3% | 0.0% | **0** | 41.7% | 0.0% | **0** | 0.0% | **0** | 100.00% | 0.00% |
| stress: all true noise 2x model | B (ToF/ARCore depth) | scan+verify | 110 | 103 | 100 | 487 | 87.9% | 7.0% | **0** | 87.4% | 0.0% | **0** | 0.0% | **0** | 100.00% | 0.30% |
| stress: all true noise 2x model | C (no depth, VIO + scale ref) | scan | 110 | 99 | 96 | 455 | 39.8% | 0.0% | **0** | 23.2% | 0.0% | **0** | 0.0% | **0** | 100.00% | 0.00% |
| stress: all true noise 2x model | C (no depth, VIO + scale ref) | scan+verify | 110 | 99 | 96 | 455 | 73.8% | 0.4% | **0** | 65.7% | 0.0% | **0** | 0.0% | **0** | 100.00% | 0.01% |
| stress: true bias 2x model, point noise nominal | A (LiDAR) | scan | 110 | 108 | 108 | 515 | 86.4% | 85.6% | **55** | 53.7% | 0.0% | **0** | 95.4% | **18** | 7.52% | 7.52% |
| stress: true bias 2x model, point noise nominal | A (LiDAR) | scan+verify | 110 | 108 | 108 | 515 | 98.4% | 94.0% | **6** | 97.2% | 82.4% | **1** | 96.3% | **2** | 7.35% | 7.35% |
| stress: true bias 2x model, point noise nominal | B (ToF/ARCore depth) | scan | 110 | 102 | 102 | 487 | 65.5% | 0.0% | **0** | 40.2% | 0.0% | **0** | 0.0% | **0** | 15.82% | 0.00% |
| stress: true bias 2x model, point noise nominal | B (ToF/ARCore depth) | scan+verify | 110 | 102 | 102 | 487 | 90.8% | 54.4% | **6** | 88.2% | 30.4% | **2** | 69.6% | **10** | 16.11% | 1.33% |
| stress: true bias 2x model, point noise nominal | C (no depth, VIO + scale ref) | scan | 110 | 104 | 100 | 491 | 39.1% | 0.0% | **0** | 23.1% | 0.0% | **0** | 0.0% | **0** | 100.00% | 0.00% |
| stress: true bias 2x model, point noise nominal | C (no depth, VIO + scale ref) | scan+verify | 110 | 104 | 100 | 491 | 76.8% | 26.7% | **6** | 72.1% | 6.7% | **0** | 0.0% | **0** | 100.00% | 1.73% |
| floors | markers + 1 laser | merge | 9 | 9 | 9 | 108 | 100.0% | 100.0% | **0** | 100.0% | 100.0% | **0** | - | **0** | 0.60% | 0.60% |
| stress: floors, true noise 2x model | markers + 1 laser | merge | 9 | 9 | 9 | 108 | 99.1% | 5.6% | **0** | 100.0% | 11.1% | **0** | - | **0** | 1.19% | 0.53% |

*false-final* = shown as final but actually outside tolerance. §8.4 needs this to be zero.

## Floors

| floor | seed | zones | anchors | keyframes | loop-closure drift (odometry only, worst zone) | chi2 / threshold | consistent | spans final | false-final spans | max span err | area err | area sigma | area final | solve time |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 10k_sqft#0 | 0 | 2 | 6 | 316 | 1.17% | 12.03 / 36.27 | yes | 6/6 | 0 | 0.22% | 0.07% | 1.74 m2 | yes | 0.02 s |
| 10k_sqft#1 | 1 | 2 | 6 | 316 | 1.51% | 10.05 / 36.27 | yes | 6/6 | 0 | 0.25% | 0.15% | 1.73 m2 | yes | 0.02 s |
| 10k_sqft#2 | 2 | 2 | 6 | 316 | 0.77% | 3.45 / 36.27 | yes | 6/6 | 0 | 0.27% | 0.39% | 1.73 m2 | yes | 0.02 s |
| 50k_sqft#0 | 0 | 12 | 20 | 1704 | 1.20% | 78.32 / 159.21 | yes | 14/14 | 0 | 0.26% | 0.03% | 5.03 m2 | yes | 0.19 s |
| 50k_sqft#1 | 1 | 12 | 20 | 1704 | 2.09% | 66.52 / 159.21 | yes | 14/14 | 0 | 0.32% | 0.16% | 5.04 m2 | yes | 0.13 s |
| 50k_sqft#2 | 2 | 12 | 20 | 1704 | 1.39% | 77.47 / 159.21 | yes | 14/14 | 0 | 0.60% | 0.11% | 5.04 m2 | yes | 0.14 s |
| 100k_sqft#0 | 0 | 15 | 24 | 2760 | 1.63% | 90.91 / 192.75 | yes | 16/16 | 0 | 0.37% | 0.02% | 9.13 m2 | yes | 0.36 s |
| 100k_sqft#1 | 1 | 15 | 24 | 2760 | 1.18% | 74.86 / 192.75 | yes | 16/16 | 0 | 0.47% | 0.03% | 9.15 m2 | yes | 0.29 s |
| 100k_sqft#2 | 2 | 15 | 24 | 2760 | 1.19% | 90.90 / 192.75 | yes | 16/16 | 0 | 0.29% | 0.15% | 9.15 m2 | yes | 0.25 s |
| 10k_sqft#0 (2x noise) | 0 | 2 | 6 | 316 | 2.33% | 48.16 / 36.27 | no | 0/6 | 0 | 0.45% | 0.15% | 1.73 m2 | no | 0.02 s |
| 10k_sqft#1 (2x noise) | 1 | 2 | 6 | 316 | 3.03% | 40.18 / 36.27 | no | 0/6 | 0 | 0.50% | 0.29% | 1.73 m2 | no | 0.02 s |
| 10k_sqft#2 (2x noise) | 2 | 2 | 6 | 316 | 1.55% | 13.80 / 36.27 | yes | 6/6 | 0 | 0.53% | 0.76% | 1.72 m2 | yes | 0.02 s |
| 50k_sqft#0 (2x noise) | 0 | 12 | 20 | 1704 | 2.39% | 313.86 / 159.21 | no | 0/14 | 0 | 0.53% | 0.07% | 5.02 m2 | no | 0.21 s |
| 50k_sqft#1 (2x noise) | 1 | 12 | 20 | 1704 | 4.12% | 266.52 / 159.21 | no | 0/14 | 0 | 0.63% | 0.31% | 5.06 m2 | no | 0.14 s |
| 50k_sqft#2 (2x noise) | 2 | 12 | 20 | 1704 | 2.80% | 310.21 / 159.21 | no | 0/14 | 0 | 1.19% | 0.21% | 5.05 m2 | no | 0.14 s |
| 100k_sqft#0 (2x noise) | 0 | 15 | 24 | 2760 | 3.30% | 365.24 / 192.75 | no | 0/16 | 0 | 0.74% | 0.06% | 9.13 m2 | no | 0.45 s |
| 100k_sqft#1 (2x noise) | 1 | 15 | 24 | 2760 | 2.34% | 299.53 / 192.75 | no | 0/16 | 0 | 0.94% | 0.07% | 9.16 m2 | no | 0.35 s |
| 100k_sqft#2 (2x noise) | 2 | 15 | 24 | 2760 | 2.36% | 365.00 / 192.75 | no | 0/16 | 0 | 0.58% | 0.29% | 9.17 m2 | no | 0.36 s |

Runtime: rooms 39.70 s, floors 3.13 s (single thread, this machine).
