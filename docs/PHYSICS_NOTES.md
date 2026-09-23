# Where the spec and physics disagree

The spec asks to be told where its requirements conflict with physics and not to fake precision. These are the conflicts found while building Phase 1. Each one comes with evidence from the code or the synthetic benchmark (`docs/validation/`).

## 1. "99% confidence" and "zero false finals" (§0.2 vs §8.4) conflict statistically

A gate that marks a value final at ≥ 99% confidence will let through about 1 in 100 values that sit right at the threshold. With the spec's 99% gate, Tier A with verification produced **1 false-final wall out of 521**: a 3.5 m wall 2.86σ off, with 99.1% confidence. Across 1,364 final walls the error z-scores follow the model closely (p95 = 1.88σ, p99 = 2.74σ), so this was a genuine tail event, not a bug.

| gate | Tier A walls final | Tier A areas final | false finals (nominal) |
|---|---|---|---|
| 99% (spec) | 96.9% | 86.2% | 1 wall |
| 99.9% | 90.8% | 72.5% | 0 |

**Decision needed:** either keep 99% and accept a small nonzero false-final rate, or raise the gate to 99.9% (`AccuracySpec::required_confidence`) and accept lower yield. The code defaults to the spec (99%).

## 2. The gate is only as good as the calibration of the systematic errors

Random noise can be measured from the scan itself. The core does this: it estimates point noise on the dominant plane, and if the device is noisier than its tier assumes, it widens RANSAC and inflates every systematic term. When all true noise was 2× the model, that check produced **0 false finals**.

Systematic errors can't be measured from one scan. These include per-wall depth bias, floor and ceiling bias, and tracking scale error. When only those were 2× the model, Tier A without verification produced **55 false-final walls out of 515** at the 99% gate (13 at 99.9%). **The confidence numbers mean nothing until §8 fits the systematic terms per device model against physical ground truth.** Every number in `core/include/measurepro/tiers.hpp` is a placeholder assumption.

## 3. Manhattan snapping at ±2° is too loose on its own (§3.7)

A wall that is really 1.5° off square, snapped to 90°, moves the far corner of a 6 m wall by 6 m × tan 1.5° ≈ **16 cm**. That breaks the 1% rule on the neighbouring walls. The core snaps a wall only if its deviation is **both** within ±2° **and** within 3σ of that wall's measured angle uncertainty. With LiDAR noise that makes the effective window about 0.1–0.3°. The `near_manhattan_1.5deg` room in the suite checks this.

## 4. Area within 1% needs a scale reference on every tier, not just Tier C (§2.6)

Area error from scale error is about 2 × the scale error. To be 99% confident of being within 1%, scale σ must be ≤ 0.19%. Tracking scale error on LiDAR phones is assumed to be about 0.3%, so **no area passed the gate without the verification measurement on any tier**. With one laser measurement, 86% of Tier A areas pass.

**Recommendation:** make the verification step mandatory for area on all tiers. The spec says only "recommended" for A and B.

## 5. Tier C (no depth sensor) will mostly produce estimates, not finals

With the assumed Tier C errors (2.5 cm points, 1.2 cm per-wall bias), a verification measurement still leaves only about 29% of walls and 7% of areas final. For Tier C to be useful, plan on two or more reference measurements, preferably on perpendicular walls, and set user expectations to "estimate".

## 6. Short walls and glass walls

- The 2 cm floor dominates spans under 2 m, so a 30 cm jog with ±2 cm tolerance is a ±7% relative requirement. Tiers B and C did not reliably detect 30 cm jog walls. The outline then fails to close and the app asks for a rescan, which is correct but costs time.
- Glass returns almost no depth. The glass-wall room always fails to close and asks for a rescan. A "manual wall" input, where the user measures the glass wall with a laser, is needed to finish those rooms. The spec's test set (§8.2) includes glass walls.

## 7. Large floors

- At floor scale the 1% rule is lenient. On a 25 m span it allows 25 cm. On a 1 lakh sq ft area it allows 93 m², against a propagated σ of about 9 m². The hard requirement is inside rooms.
- VIO drift is mostly **systematic**: scale error and heading bias. White-noise odometry models can't represent it and hide outliers. The core estimates a per-session scale error and yaw-bias rate in the pose graph. With that, the residual χ² test behaves correctly: every nominal floor passes it and 8 of 9 floors with 2× noise are flagged.
- One marker moved by up to 0.8 m between sessions is **not reliably detectable** from a single observation, because a 25 m odometry leg can legitimately bend that much. Gross moves (1.5 m) are detected. In the tests a subtle move never produced a false final, but that isn't a proof. Treat markers as fixed infrastructure and tape them down.
- "One laser measurement between two far anchors": the diagonal of a 1 lakh sq ft floor is about 150 m. That is past most handheld lasers (typically ≤ 100 m, and ±1.5 mm holds only at short range). It needs a total station, or several chained laser shots that each add error.
- The graph is 2D (x, y, yaw), with gravity from the IMU. That's the standard 4-DoF formulation, but it assumes one flat floor. Ramps, split levels and multi-storey merges are out of scope.

## 8. Wi-Fi RTT and UWB (§0.3, §5, §6)

The spec is right. Wi-Fi RTT (1–2 m) is a coarse hint only and is not used in any dimension. UWB ranging at about 10 cm is weaker than an A3 ArUco marker at 2 m (about 1 cm). It helps connect zones where markers aren't visible, not precision.

## 9. RoomPlan's "±1 cm / 5 m" (§4, Tier A)

Apple doesn't publish a RoomPlan accuracy spec. Treat this figure as unverified until §8 measures it on your devices.
