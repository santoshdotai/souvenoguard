#include <random>

#include "measurepro/pose_graph.hpp"
#include "test_framework.hpp"

using namespace mp;

namespace {
Mat3 diag3(double st, double sth) { return Vec3(1 / (st * st), 1 / (st * st), 1 / (sth * sth)).asDiagonal(); }
}  // namespace

TEST(pose_algebra) {
  Pose2 a{1, 2, 0.3}, b{-0.5, 0.7, -1.2};
  const Pose2 ab = a.compose(b);
  const Pose2 back = a.between(ab);
  CHECK_NEAR(back.x, b.x, 1e-12);
  CHECK_NEAR(back.y, b.y, 1e-12);
  CHECK_NEAR(back.theta, b.theta, 1e-12);
  const Vec2 p(0.3, -2);
  CHECK((a.inverse_transform(a.transform(p)) - p).norm() < 1e-12);
}

TEST(loop_closure_reduces_drift) {
  std::mt19937_64 g(1);
  std::normal_distribution<double> n(0, 1);
  // 10 m square, 0.5 m steps.
  std::vector<Pose2> gt;
  for (int side = 0; side < 4; ++side) {
    for (int s = 0; s < 20; ++s) {
      const double t = s * 0.5;
      const double th = side * kPi / 2;
      Vec2 start = side == 0 ? Vec2(0, 0) : side == 1 ? Vec2(10, 0) : side == 2 ? Vec2(10, 10) : Vec2(0, 10);
      gt.push_back({start.x() + std::cos(th) * t, start.y() + std::sin(th) * t, th});
    }
  }
  PoseGraph pg;
  std::vector<int> v;
  for (size_t k = 0; k < gt.size(); ++k) v.push_back(pg.add_pose());
  pg.add_prior_pose(v[0], gt[0], Mat3::Identity() * 1e8);
  const double st = 0.01, sth = deg2rad(0.3);
  for (size_t k = 0; k + 1 < gt.size(); ++k) {
    Pose2 d = gt[k].between(gt[k + 1]);
    d.x += n(g) * st;
    d.y += n(g) * st;
    d.theta += n(g) * sth + deg2rad(0.1);  // heading bias -> drift
    pg.add_between(v[k], v[k + 1], d, diag3(st, sth), FactorKind::Odometry);
  }
  CHECK(pg.initialize());
  const double drift_before = (pg.pose(v.back()).t() - gt.back().t()).norm();
  pg.add_between(v.back(), v[0], gt.back().between(gt[0]), diag3(0.01, deg2rad(0.2)),
                 FactorKind::LoopClosure);
  SolveReport rep = pg.optimize();
  CHECK(rep.converged);
  const double err_after = (pg.pose(v.back()).t() - gt.back().t()).norm();
  CHECK(drift_before > 0.3);
  CHECK(err_after < 0.5 * drift_before);
}

TEST(covariance_matches_analytic_chain) {
  // x0 fixed, x1 = x0 + odom with sigma s along x: var(x1.x) = s^2.
  PoseGraph pg;
  const int a = pg.add_pose({0, 0, 0}, true), b = pg.add_pose({1, 0, 0}, true);
  pg.add_prior_pose(a, {0, 0, 0}, Mat3::Identity() * 1e12);
  pg.add_between(a, b, {1, 0, 0}, diag3(0.05, 0.01), FactorKind::Odometry);
  pg.optimize();
  const Eigen::MatrixXd C = pg.covariance({b});
  CHECK_NEAR(C(0, 0), 0.05 * 0.05, 1e-6);
  // x0's heading is fixed by the prior, so no lever-arm term: residual is in frame 0.
  CHECK_NEAR(C(1, 1), 0.05 * 0.05, 1e-6);
  CHECK_NEAR(C(2, 2), 0.01 * 0.01, 1e-8);
}

TEST(lever_arm_from_uncertain_heading) {
  // Now x0's heading is uncertain (0.02 rad): lateral var of x1 gains (1 m * 0.02)^2.
  PoseGraph pg;
  const int a = pg.add_pose({0, 0, 0}, true), b = pg.add_pose({1, 0, 0}, true);
  pg.add_prior_pose(a, {0, 0, 0}, Vec3(1e12, 1e12, 1 / (0.02 * 0.02)).asDiagonal());
  pg.add_between(a, b, {1, 0, 0}, diag3(0.05, 0.01), FactorKind::Odometry);
  pg.optimize();
  const Eigen::MatrixXd C = pg.covariance({b});
  CHECK_NEAR(C(1, 1), 0.05 * 0.05 + 0.02 * 0.02, 1e-6);
}

TEST(calibrated_odometry_recovers_scale_bias) {
  // Straight 20 m walk, VIO over-reports distance by 2%; two markers 20 m apart fix it.
  PoseGraph pg;
  std::vector<int> v;
  for (int k = 0; k <= 40; ++k) v.push_back(pg.add_pose());
  const int calib = pg.add_point(Vec2::Zero(), true);
  pg.add_prior_point(calib, Vec2::Zero(), Vec2(1e4, 1e6).asDiagonal());
  pg.add_prior_pose(v[0], {0, 0, 0}, Mat3::Identity() * 1e10);
  for (int k = 0; k < 40; ++k)
    pg.add_between_calibrated(v[k], v[k + 1], calib, {0.5 * 1.02, 0, 0}, diag3(0.003, 0.001));
  pg.add_prior_pose(v[40], {20, 0, 0}, diag3(0.005, 0.01));
  CHECK(pg.initialize());
  pg.optimize();
  CHECK_NEAR(pg.point(calib)(0), 0.02, 0.002);
  CHECK_NEAR(pg.pose(v[20]).x, 10.0, 0.01);
}

TEST(range_and_point_observation) {
  PoseGraph pg;
  const int kf = pg.add_pose();
  const int p1 = pg.add_point(), p2 = pg.add_point();
  pg.add_prior_pose(kf, {0, 0, 0}, Mat3::Identity() * 1e10);
  pg.add_point_obs(kf, p1, Vec2(2.0, 0.0), Mat2::Identity() * 1e2, FactorKind::Corner);  // 10 cm sigma
  pg.add_point_obs(kf, p2, Vec2(-2.0, 0.0), Mat2::Identity() * 1e2, FactorKind::Corner);
  pg.add_range(p1, p2, 4.2, 0.001);  // precise laser disagrees by 20 cm
  CHECK(pg.initialize());
  pg.optimize();
  CHECK_NEAR((pg.point(p1) - pg.point(p2)).norm(), 4.2, 0.002);
  const Eigen::MatrixXd C = pg.covariance({p1, p2});
  CHECK(C.rows() == 4);
  // Distance variance is tiny after the range; each point still ~7 cm along x.
  CHECK(C(0, 0) > 0.001);
}

TEST(huber_rejects_bad_loop_closure) {
  PoseGraph pg;
  std::vector<int> v;
  for (int k = 0; k < 5; ++k) v.push_back(pg.add_pose());
  pg.add_prior_pose(v[0], {0, 0, 0}, Mat3::Identity() * 1e8);
  for (int k = 0; k < 4; ++k)
    pg.add_between(v[k], v[k + 1], {1, 0, 0}, diag3(0.01, 0.002), FactorKind::Odometry);
  // Wrong place recognition: claims pose 4 is at pose 0.
  pg.add_between(v[4], v[0], {0, 0, 0}, diag3(0.01, 0.002), FactorKind::LoopClosure, 3.0);
  CHECK(pg.initialize());
  auto rep = pg.optimize();
  // With Huber the trajectory is bent but not collapsed.
  CHECK(pg.pose(v[4]).x > 2.0);
  CHECK(rep.by_kind[FactorKind::LoopClosure].max_norm > 10.0);
}

TEST(initialize_detects_disconnected) {
  PoseGraph pg;
  const int a = pg.add_pose(), b = pg.add_pose();
  pg.add_prior_pose(a, {0, 0, 0}, Mat3::Identity());
  (void)b;
  CHECK(!pg.initialize());
}

TEST_MAIN()
