// Synthetic test harness (§8.6, §9.1): rooms and floors with known geometry
// and injected sensor noise, used by unit tests and the mp_bench tool.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "measurepro/floor_merge.hpp"
#include "measurepro/tiers.hpp"
#include "measurepro/zones.hpp"

namespace mp {

struct SynthOpening {
  int wall = 0;         // polygon edge index (vertex wall -> wall+1)
  double u0 = 0, u1 = 0;
  double bottom = 0, top = 0;
};

struct SynthFurniture {  // axis-aligned in room frame
  Vec2 min, max;
  double height = 0.8;
};

struct SynthRoomSpec {
  std::string name;
  std::vector<Vec2> polygon;  // CCW, room frame
  double ceiling = 2.7;
  std::vector<SynthOpening> openings;
  std::vector<SynthFurniture> furniture;
  std::vector<std::vector<Vec2>> columns;  // CCW footprints, floor to ceiling
  int glass_wall = -1;                     // this edge returns few points
  double glass_keep = 0.03;
  double noise_mult = 1.0;                 // e.g. low light
  double density_mult = 1.0;
};

struct SensorSim {
  TierAssumptions a;
  bool labels = true;
};

struct SynthRoomSample {
  PointCloud cloud;
  std::vector<Vec2> gt_polygon;  // world frame, true metric scale
  double gt_ceiling = 0;
  double true_scale_error = 0;   // cloud = (1 + e) * truth
};

SynthRoomSample synthesize_room(const SynthRoomSpec& spec, const SensorSim& sensor, uint64_t seed);

// >= 20 rooms covering §8.2: small, large, L/U/T-shaped, cluttered, glass
// wall, columns, non-Manhattan, near-Manhattan trap, low light.
std::vector<SynthRoomSpec> standard_room_suite();

struct FloorSimParams {
  std::vector<Vec2> outline;  // CCW floor boundary
  ZonePlanParams zones;
  double step = 0.5;          // keyframe spacing (m)
  double path_inset = 1.0;    // walk the zone core rectangle inset by this
  // Truth (what the simulated VIO actually does)
  double odo_scale_bias_sigma = 0.005;   // per session
  double odo_yaw_bias_deg_per_m = 0.03;  // per session, sigma
  double odo_white_t = 0.003;            // per step (m)
  double odo_white_theta_deg = 0.05;     // per step
  // Model (what the solver is told)
  double odo_model_t = 0.004;            // white sigma per step (m); bias is estimated
  double odo_model_theta_deg = 0.07;     // white sigma per step
  double observe_range = 3.5;
  double marker_sigma_base = 0.004, marker_sigma_per_m = 0.004;
  double marker_sigma_theta_deg = 1.0;
  double corner_sigma_base = 0.010, corner_sigma_per_m = 0.005;
  double loop_sigma_t = 0.01, loop_sigma_theta_deg = 0.2;
  bool laser_between_far_anchors = true;
  double laser_sigma = 0.003;
  double laser_max_range = 200.0;
  double model_mismatch = 1.0;           // >1: truth noisier than the solver believes
  uint64_t seed = 1;
};

struct FloorSimResult {
  ZonePlan plan;
  std::vector<ZoneBundle> bundles;
  std::vector<AnchorRange> ranges;
  std::map<int, Pose2> gt_markers;
  std::map<int, Vec2> gt_corners;
  std::vector<int> outline_ids;  // CCW corner ids
};

FloorSimResult simulate_floor(const FloorSimParams& params);

// Rectangle helper (CCW) of the given area and aspect ratio.
std::vector<Vec2> rectangle_outline(double area_m2, double aspect);

}  // namespace mp
