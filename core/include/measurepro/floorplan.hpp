// Room floor-plan extraction (§3.6–§3.10).
//
//   cloud -> RANSAC planes -> floor / ceiling / wall classification
//         -> 2D wall lines with covariance -> endpoint linking into a closed
//            polygon (outer boundary + obstacle rings)
//         -> Manhattan snap (only when statistically consistent)
//         -> openings + coverage per wall
//         -> Monte-Carlo propagation -> per-wall / area / ceiling sigma
//         -> gatekeeper (final / rescan)
//
// Two-step API so the single verification measurement (§2.6) can refine
// scale without re-running the geometry: build() then evaluate(), or
// apply_verification() on the stored model.
#pragma once

#include <string>
#include <vector>

#include "measurepro/gate.hpp"
#include "measurepro/plane_fit.hpp"
#include "measurepro/types.hpp"

namespace mp {

// 2D line n(phi) . p = d with n = (cos phi, sin phi); cov is over (phi, d).
struct Line2 {
  double phi = 0.0;
  double d = 0.0;
  Mat2 cov = Mat2::Zero();

  Vec2 normal() const;
  Vec2 dir() const;  // (-sin phi, cos phi)
};

// Intersection of two lines. Returns false when nearly parallel.
bool intersect(const Line2& a, const Line2& b, Vec2* out, double min_sin = 1e-3);

// Error sources beyond the per-point scatter that the least-squares fit sees.
// Values are per-device-tier assumptions until calibrated by §8.
struct NoiseModel {
  double point_sigma = 0.008;      // expected per-point noise for this device tier (m)
  bool adaptive = true;            // measure actual noise; widen RANSAC and inflate
                                   // systematic terms when it exceeds point_sigma
  double wall_offset_sys = 0.004;  // per-wall systematic depth bias sigma (m)
  double height_sys = 0.004;       // floor/ceiling plane systematic bias (m)
  int n_eff_max = 300;             // caps sqrt(N) gain: neighbouring points are correlated
  double scale_sigma = 0.003;      // fractional scale uncertainty (tracking / reference)
};

struct ExtractParams {
  RansacParams ransac;
  NoiseModel noise;
  AccuracySpec spec;
  bool use_labels = true;             // drop Clutter-labelled points if labels exist
  double vertical_tol_deg = 5.0;      // wall normal within this of horizontal
  double min_wall_height_frac = 0.6;  // of floor-ceiling height: rejects furniture faces
  double min_wall_length = 0.25;
  double segment_gap = 1.5;           // split coplanar pieces separated by more than this
  double merge_angle_deg = 2.0;       // coplanar merge
  double merge_offset = 0.04;
  double corner_link_max = 1.2;       // max endpoint-to-corner distance for linking
  double corner_gap_max = 0.30;       // unobserved corner beyond this -> not final
  bool manhattan = true;
  double manhattan_window_deg = 2.0;  // spec window (upper bound only)
  double manhattan_nsigma = 3.0;      // AND deviation must be within n-sigma of noise
  int mc_samples = 2000;
  uint64_t seed = 7;
};

struct Opening {
  enum class Type { Door, Window, Occluded };
  Type type = Type::Occluded;
  double u0 = 0, u1 = 0;          // along-wall range from wall start (m)
  double bottom = 0, top = 0;     // height above floor (m)
  double width() const { return u1 - u0; }
};

struct WallResult {
  int id = 0;
  Vec2 start = Vec2::Zero(), end = Vec2::Zero();  // corners, CCW order
  double length = 0;              // m (scale applied)
  double sigma = 0;               // 1-sigma (m)
  double bias = 0;                // Monte-Carlo mean minus nominal (m)
  GateDecision gate;
  double coverage = 0;            // fraction of wall surface observed (excl. openings)
  bool snapped = false;           // Manhattan prior applied
  bool corner_unobserved = false; // an adjacent corner was extrapolated too far
  std::vector<Opening> openings;
};

struct FloorPlan {
  bool ok = false;
  std::string error;
  std::vector<std::string> warnings;

  std::vector<Vec2> polygon;  // CCW corners
  std::vector<WallResult> walls;
  std::vector<std::vector<Vec2>> obstacles;  // inner rings (columns, closed shafts)

  double area = 0, area_sigma = 0, area_bias = 0;
  GateDecision area_gate;

  double ceiling_height = 0, ceiling_sigma = 0;
  bool has_ceiling = false;
  GateDecision ceiling_gate;

  double scale = 1.0, scale_sigma = 0.0;
  bool all_final = false;

  std::vector<int> weak_walls() const;  // walls needing rescan
};

// Everything needed to (re)evaluate a plan. Produced by build().
struct PlanModel {
  std::vector<Line2> lines;        // outer ring, CCW order
  std::vector<Vec2> centroid;      // per wall: point centroid (xy)
  std::vector<double> var_delta;   // per wall: offset variance at centroid
  std::vector<int> manhattan_k;    // per wall: phi = theta0 + k*pi/2 when snapped
  double manhattan_theta = 0, manhattan_var = 0;
  std::vector<Vec2> seg_a, seg_b;  // observed segment extents per wall (unscaled)
  std::vector<double> coverage;
  std::vector<std::vector<Opening>> openings;  // along-wall coords of the nominal corners
  std::vector<bool> snapped;
  std::vector<std::vector<Line2>> obstacle_rings;
  double floor_z = 0, floor_var = 0;
  double ceil_z = 0, ceil_var = 0;
  bool has_ceiling = false;
  double scale = 1.0;
  double scale_sigma = 0.0;
  double prior_scale_sigma = 0.0;   // scan-only scale uncertainty (before any verification)
  bool verification_inconsistent = false;
  double measured_point_sigma = 0;  // robust estimate from the dominant plane
  double noise_inflation = 1.0;     // applied to systematic terms
  std::vector<std::string> warnings;
};

class FloorPlanExtractor {
 public:
  explicit FloorPlanExtractor(ExtractParams params = {});

  bool build(const PointCloud& cloud, PlanModel* model, std::string* error) const;
  FloorPlan evaluate(const PlanModel& model) const;
  FloorPlan extract(const PointCloud& cloud, PlanModel* model_out = nullptr) const;

  // §2.6: user measured wall `wall_index` as `measured_m` +/- `sigma_m`
  // (laser or tape). Re-estimates scale and its uncertainty.
  FloorPlan apply_verification(PlanModel* model, int wall_index, double measured_m,
                               double sigma_m) const;

  const ExtractParams& params() const { return params_; }

 private:
  ExtractParams params_;
};

}  // namespace mp
