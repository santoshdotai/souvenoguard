// Large-floor merge (§5): each zone scan (possibly from a different phone or
// session) is exported as a ZoneBundle — keyframe odometry, marker and corner
// observations, loop closures. The merger stacks all bundles into one global
// pose graph tied together by shared anchor markers (and optional UWB / laser
// ranges), solves it, and reports drift, residuals, per-wall and area
// uncertainty with the same gate as rooms.
#pragma once

#include <iosfwd>
#include <map>
#include <string>
#include <vector>

#include "measurepro/gate.hpp"
#include "measurepro/pose_graph.hpp"

namespace mp {

struct KeyframeLink {  // odometry from keyframe k to k+1 (VIO)
  Pose2 delta;
  Mat3 info = Mat3::Identity();
};
struct MarkerObservation {  // 6-DoF ArUco/ChArUco pose projected to SE(2)
  int keyframe = 0;
  int marker_id = 0;
  Pose2 rel;  // marker pose in keyframe frame
  Mat3 info = Mat3::Identity();
};
struct CornerObservation {  // wall corner (floor-plane intersection) from depth
  int keyframe = 0;
  int corner_id = 0;
  Vec2 rel = Vec2::Zero();  // corner in keyframe frame
  Mat2 info = Mat2::Identity();
};
struct LoopClosureObs {  // place recognition: rel = X_from^-1 * X_to
  int kf_from = 0, kf_to = 0;
  Pose2 rel;
  Mat3 info = Mat3::Identity();
};

struct ZoneBundle {
  int zone_id = 0;
  std::string device_id;
  std::string session_id;
  int num_keyframes = 0;
  std::vector<KeyframeLink> odometry;  // num_keyframes - 1 entries
  std::vector<MarkerObservation> markers;
  std::vector<CornerObservation> corners;
  std::vector<LoopClosureObs> loops;
};

struct AnchorRange {  // UWB ranging or laser / total-station between anchors
  int marker_a = 0, marker_b = 0;
  double distance = 0;
  double sigma = 0.01;
  std::string source;
};

// Plain-text bundle format for offline hand-off (file share / QR chunks).
void write_bundle(const ZoneBundle& b, std::ostream& os);
bool read_bundle(std::istream& is, ZoneBundle* b, std::string* error);

struct MergeParams {
  int origin_marker = 0;          // defines the floor frame
  AccuracySpec spec;
  double chi2_z = 3.09;           // residual consistency gate: chi2 test at p = 0.001
  double max_outlier_norm = 5.0;  // any marker/corner/loop/range residual above this (sigma)
  double loop_huber = 3.0;        // robust kernel on loop closures (Mahalanobis)
  double marker_huber = 3.0;
  // Estimate per-session VIO scale error and heading-bias rate (drift model).
  bool estimate_odometry_drift = true;
  double odo_scale_prior_sigma = 0.01;          // 1%
  double odo_yaw_bias_prior_deg_per_m = 0.1;
};

struct ZoneDrift {
  int zone_id = 0;
  std::string session_id;
  double est_scale_error = 0;      // estimated VIO scale error (fraction)
  double est_yaw_bias_deg_per_m = 0;
  double path_length = 0;
  double closure_gap_m = 0;       // odometry-only gap at loop closure
  double closure_gap_pct = 0;     // of path length
  double closure_yaw_deg = 0;
  bool has_loop = false;
};

struct MergedWall {
  int from_corner = 0, to_corner = 0;
  Vec2 a = Vec2::Zero(), b = Vec2::Zero();
  double length = 0, sigma = 0;
  GateDecision gate;
};

struct MergeResult {
  bool ok = false;
  std::string error;
  std::vector<std::string> warnings;

  std::map<int, Pose2> markers;
  std::map<int, Mat3> marker_cov;           // marginal, in the origin marker's frame
  std::vector<int> marker_order;             // ids in marker_joint_cov order
  Eigen::MatrixXd marker_joint_cov;          // 3 x 3 blocks per marker
  double marker_distance_sigma(int a, int b) const;
  std::map<int, Vec2> corners;

  std::vector<Vec2> outline;
  std::vector<MergedWall> walls;
  double area = 0, area_sigma = 0;
  GateDecision area_gate;

  std::vector<ZoneDrift> drift;
  SolveReport solve;
  double chi2_per_dof = 0;
  double chi2_threshold = 0;
  bool consistent = false;
  bool all_final = false;
};

class FloorMerger {
 public:
  explicit FloorMerger(MergeParams params = {});
  void add_bundle(ZoneBundle b);
  void add_range(const AnchorRange& r);
  const std::vector<ZoneBundle>& bundles() const { return bundles_; }

  // `outline_corner_ids`: corner ids in boundary order (CW or CCW).
  MergeResult solve(const std::vector<int>& outline_corner_ids) const;

 private:
  MergeParams params_;
  std::vector<ZoneBundle> bundles_;
  std::vector<AnchorRange> ranges_;
};

}  // namespace mp
