#include "measurepro/tiers.hpp"

#include <algorithm>

namespace mp {

const char* tier_name(DeviceTier t) {
  switch (t) {
    case DeviceTier::A: return "A (LiDAR)";
    case DeviceTier::B: return "B (ToF/ARCore depth)";
    case DeviceTier::C: return "C (no depth, VIO + scale ref)";
  }
  return "?";
}

TierAssumptions tier_assumptions(DeviceTier t) {
  switch (t) {
    case DeviceTier::A:
      return {0.008, 0.004, 0.003, 0.003, 500, 0.01, 0.02, false};
    case DeviceTier::B:
      return {0.015, 0.008, 0.006, 0.005, 350, 0.02, 0.04, false};
    case DeviceTier::C:
      return {0.025, 0.012, 0.010, 0.010, 250, 0.03, 0.05, true};
  }
  return {0.025, 0.012, 0.010, 0.010, 250, 0.03, 0.05, true};
}

ExtractParams extract_params_for_tier(DeviceTier t) {
  const TierAssumptions a = tier_assumptions(t);
  ExtractParams p;
  p.ransac.dist_thresh = std::max(0.02, 2.5 * a.point_sigma);
  p.ransac.min_inliers = 150;
  p.noise.point_sigma = a.point_sigma;
  p.noise.wall_offset_sys = a.wall_bias_sigma;
  p.noise.height_sys = a.height_bias_sigma;
  p.noise.scale_sigma = a.scale_sigma;
  p.merge_offset = std::max(0.04, 3.0 * a.point_sigma);
  return p;
}

}  // namespace mp
