// 2D pose-graph optimiser (§3.5) — the drop-in stand-in for Ceres/GTSAM in
// the core. Poses are (x, y, yaw); roll/pitch come from gravity (IMU) and are
// not estimated, which is the standard 4-DoF formulation for VIO loop closure.
// Height (z) is handled per zone from the floor plane.
//
// Variables: Pose2 (3-dof) or Point2 (2-dof, e.g. a wall corner).
// Factors : prior, between (VIO odometry, loop closure, marker 6-DoF
//           observation projected to SE(2)), point observation (depth to a
//           corner), range (UWB, laser between anchors).
// Solver  : Levenberg–Marquardt on the sparse normal equations (Eigen
//           SimplicialLDLT), optional Huber robust kernel per factor.
#pragma once

#include <Eigen/Core>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "measurepro/types.hpp"

namespace mp {

enum class FactorKind { Prior, Odometry, LoopClosure, Marker, Corner, Range };
const char* factor_kind_name(FactorKind k);

struct Pose2 {
  double x = 0, y = 0, theta = 0;
  Vec2 t() const { return Vec2(x, y); }
  Vec3 vec() const { return Vec3(x, y, theta); }
  static Pose2 from(const Vec3& v) { return {v(0), v(1), v(2)}; }
  Pose2 compose(const Pose2& o) const;   // this * o
  Pose2 inverse() const;
  Pose2 between(const Pose2& o) const;   // this^-1 * o
  Vec2 transform(const Vec2& p) const;   // this * p
  Vec2 inverse_transform(const Vec2& p) const;
};

struct SolveReport {
  bool converged = false;
  int iterations = 0;
  double initial_cost = 0;
  double final_cost = 0;       // 0.5 * sum of robustified squared Mahalanobis errors
  int dof = 0;                 // residual dimensions - variable dimensions
  double chi2 = 0;             // sum of squared Mahalanobis errors (non-robust)
  struct KindStats {
    int count = 0;
    double chi2 = 0;
    double max_norm = 0;       // max Mahalanobis norm of one factor
  };
  std::map<FactorKind, KindStats> by_kind;
  std::string message;
};

class PoseGraph {
 public:
  PoseGraph();
  ~PoseGraph();
  PoseGraph(PoseGraph&&) noexcept;
  PoseGraph& operator=(PoseGraph&&) noexcept;

  int add_pose(const Pose2& init = {}, bool initialized = false);
  int add_point(const Vec2& init = Vec2::Zero(), bool initialized = false);

  void add_prior_pose(int v, const Pose2& z, const Mat3& info);
  void add_prior_point(int v, const Vec2& z, const Mat2& info);
  // z = Xi^-1 * Xj, residual in frame i.
  void add_between(int i, int j, const Pose2& z, const Mat3& info, FactorKind kind,
                   double huber_delta = 0.0);
  // Odometry with a per-session drift-calibration variable `calib` (a Point2
  // holding [scale_error, yaw_bias_rad_per_m]): VIO drift is mostly
  // systematic (scale and heading bias), which white noise cannot model.
  //   z.t = (1 + scale_error) * dt_true,  z.theta = dtheta_true + yaw_bias * |z.t|
  void add_between_calibrated(int i, int j, int calib, const Pose2& z, const Mat3& info,
                              FactorKind kind = FactorKind::Odometry);
  // z = point expressed in pose frame.
  void add_point_obs(int pose, int point, const Vec2& z, const Mat2& info, FactorKind kind,
                     double huber_delta = 0.0);
  // |pos(a) - pos(b)| = dist; a, b may be poses or points.
  void add_range(int a, int b, double dist, double sigma, FactorKind kind = FactorKind::Range,
                 double huber_delta = 0.0);

  int num_variables() const;
  bool is_pose(int v) const;
  bool is_initialized(int v) const;
  Pose2 pose(int v) const;
  Vec2 point(int v) const;
  Vec2 position(int v) const;  // translation of a pose or the point itself
  void set_pose(int v, const Pose2& p);
  void set_point(int v, const Vec2& p);

  // Breadth-first initialisation of uninitialised variables along factors
  // from initialised ones. Returns false if some variable stays unreachable.
  bool initialize();

  SolveReport optimize(int max_iterations = 100);

  // Joint marginal covariance of the listed variables (ordered, stacked by
  // each variable's dimension). Valid after optimize().
  Eigen::MatrixXd covariance(const std::vector<int>& vars) const;
  int dim(int v) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mp
