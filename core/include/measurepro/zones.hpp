// Large-floor zone planner (§5). Splits a floor outline into scan zones on a
// grid, adds 10–15% overlap, and places anchor markers at zone junctions so
// every zone sees shared anchors with its neighbours.
#pragma once

#include <vector>

#include "measurepro/types.hpp"

namespace mp {

struct ZonePlanParams {
  double single_zone_max_m2 = 5000.0 / kSqftPerM2;  // <= 5,000 sq ft: no zoning
  double target_zone_m2 = 7500.0 / kSqftPerM2;      // aim between 5k and 10k sq ft
  double max_zone_m2 = 10000.0 / kSqftPerM2;
  double overlap_frac = 0.12;                        // of zone side, each direction
  double anchor_inset = 1.5;                         // keep markers off the walls (m)
};

struct Zone {
  int id = 0;
  int gx = 0, gy = 0;          // grid cell
  Vec2 core_min = Vec2::Zero(), core_max = Vec2::Zero();  // non-overlapping cell
  Vec2 scan_min = Vec2::Zero(), scan_max = Vec2::Zero();  // cell grown by the overlap
  std::vector<int> anchors;    // anchor ids inside this zone's scan area
  double core_area() const { return (core_max - core_min).prod(); }
};

struct AnchorSite {
  int id = 0;
  Vec2 pos = Vec2::Zero();
  bool on_boundary = false;
};

struct ZonePlan {
  std::vector<Zone> zones;
  std::vector<AnchorSite> anchors;
  int nx = 1, ny = 1;
  double floor_area_m2 = 0;
  bool single_zone = true;
};

// `outline` is the approximate floor boundary (CCW or CW), e.g. from a
// sketch, an existing drawing, or a quick low-res walk-through.
ZonePlan plan_zones(const std::vector<Vec2>& outline, const ZonePlanParams& params = {});

}  // namespace mp
