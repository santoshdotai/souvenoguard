// §8 validation ("infill check") and the in-app Accuracy Test Mode backend:
// compare reported measurements with ground truth, check the confidence gate
// never lets an out-of-tolerance value through as final, write a CSV report.
#pragma once

#include <iosfwd>
#include <string>
#include <vector>

#include "measurepro/floor_merge.hpp"
#include "measurepro/floorplan.hpp"

namespace mp {

struct GroundTruth {
  std::string name;
  std::vector<double> wall_lengths;  // same order/ids as the app's walls
  double area = 0;                   // m^2, 0 = not measured
  double ceiling = 0;                // m, 0 = not measured
};

struct ItemError {
  std::string what;  // "wall 3", "area", "ceiling", "span 4-5"
  double truth = 0, measured = 0, sigma = 0;
  double abs_err = 0, pct_err = 0, tol = 0;
  bool within = false;
  bool is_final = false;
  bool false_final() const { return is_final && !within; }
};

struct SpaceReport {
  std::string name;
  std::string tier;
  std::string mode;  // e.g. "scan", "scan+verify"
  bool plan_ok = false;
  bool topology_ok = false;
  std::string error;
  std::vector<ItemError> walls;
  std::vector<ItemError> areas;     // 0 or 1 entry
  std::vector<ItemError> ceilings;  // 0 or 1 entry
  double loop_drift_pct = -1;       // -1 = n/a
};

// Accuracy Test Mode: ground truth keyed by the app's wall ids.
SpaceReport evaluate_plan(const FloorPlan& plan, const GroundTruth& gt, const AccuracySpec& spec);

// Synthetic: find the cyclic offset aligning a measured polygon to the truth
// polygon (both CCW). Returns -1 if the vertex counts differ or no alignment
// is within `max_corner_err` metres.
int match_polygon(const std::vector<Vec2>& measured, const std::vector<Vec2>& truth,
                  double max_corner_err = 0.5);

// Ground truth for a measured plan from a truth polygon (synthetic).
bool ground_truth_from_polygon(const FloorPlan& plan, const std::vector<Vec2>& truth_poly,
                               double ceiling, GroundTruth* gt);

SpaceReport evaluate_merge(const std::string& name, const MergeResult& res,
                           const std::map<int, Vec2>& gt_corners, const std::vector<int>& outline_ids,
                           const AccuracySpec& spec);

struct ValidationSummary {
  int spaces = 0, plans_ok = 0, topology_ok = 0;
  int walls_reported = 0, walls_within = 0, walls_final = 0, walls_false_final = 0;
  int areas_reported = 0, areas_within = 0, areas_final = 0, areas_false_final = 0;
  int ceil_reported = 0, ceil_within = 0, ceil_final = 0, ceil_false_final = 0;
  double max_wall_pct_err = 0, max_area_pct_err = 0;
  double max_final_wall_pct_err = 0;

  // §8.4 on the values the app would present as final (the gate's job):
  // zero false finals for walls, areas and ceilings.
  bool gate_pass() const {
    return walls_false_final == 0 && areas_false_final == 0 && ceil_false_final == 0;
  }
  // §8.4 raw accuracy on every reported value (before the gate).
  bool raw_pass() const {
    return walls_reported > 0 && walls_within >= 0.99 * walls_reported &&
           areas_within == areas_reported;
  }
};

ValidationSummary summarize(const std::vector<SpaceReport>& reports);
void write_csv(const std::vector<SpaceReport>& reports, std::ostream& os);

}  // namespace mp
