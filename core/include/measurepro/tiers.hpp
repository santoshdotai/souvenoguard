// Device tiers (§4) and the error-model assumptions attached to each.
//
// THESE NUMBERS ARE ASSUMPTIONS, NOT MEASUREMENTS. They drive both the
// synthetic simulator and the solver's noise model, so synthetic results
// only show the pipeline is self-consistent. Replace them with values fitted
// from the §8 ground-truth campaign (per device model) before any accuracy
// claim is made.
#pragma once

#include <string>

#include "measurepro/floorplan.hpp"

namespace mp {

enum class DeviceTier { A, B, C };

const char* tier_name(DeviceTier t);

struct TierAssumptions {
  double point_sigma;      // per-point depth noise (m)
  double wall_bias_sigma;  // per-wall systematic offset (m)
  double height_bias_sigma;
  double scale_sigma;      // fractional scale error of tracking before verification
  double density;          // fused points per m^2 of observed surface
  double outlier_frac;
  double label_error;      // segmentation mislabel rate
  bool requires_scale_reference;
};

TierAssumptions tier_assumptions(DeviceTier t);

// Extraction parameters matching a tier's assumptions.
ExtractParams extract_params_for_tier(DeviceTier t);

}  // namespace mp
