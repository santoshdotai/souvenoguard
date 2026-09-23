#include <Eigen/Geometry>
#include <random>

#include "measurepro/plane_fit.hpp"
#include "test_framework.hpp"

using namespace mp;

TEST(pca_recovers_plane) {
  std::mt19937_64 g(3);
  std::normal_distribution<double> n(0, 0.005);
  std::uniform_real_distribution<double> u(-2, 2);
  std::vector<Vec3> pts;
  const Vec3 normal = Vec3(1, 2, 0.1).normalized();
  const double d = 1.5;
  // Build an orthonormal basis in the plane.
  const Vec3 e1 = normal.unitOrthogonal(), e2 = normal.cross(e1);
  for (int i = 0; i < 5000; ++i) pts.push_back(normal * (d + n(g)) + e1 * u(g) + e2 * u(g));
  std::vector<int> idx(pts.size());
  for (size_t i = 0; i < idx.size(); ++i) idx[i] = static_cast<int>(i);
  Plane3 p = fit_plane_pca(pts, idx);
  if (p.n.dot(normal) < 0) {
    p.n = -p.n;
    p.d = -p.d;
  }
  CHECK(p.n.dot(normal) > 0.99999);
  CHECK_NEAR(p.d, d, 1e-3);
  CHECK_NEAR(p.rms, 0.005, 5e-4);
}

TEST(ransac_box_room_finds_six_planes) {
  std::mt19937_64 g(5);
  std::normal_distribution<double> n(0, 0.005);
  std::uniform_real_distribution<double> u(0, 1);
  const double W = 5, D = 4, H = 2.7;
  std::vector<Vec3> pts;
  for (int i = 0; i < 4000; ++i) {
    pts.emplace_back(u(g) * W, u(g) * D, n(g));                  // floor
    pts.emplace_back(u(g) * W, u(g) * D, H + n(g));              // ceiling
    pts.emplace_back(n(g), u(g) * D, u(g) * H);                  // x=0
    pts.emplace_back(W + n(g), u(g) * D, u(g) * H);              // x=W
    pts.emplace_back(u(g) * W, n(g), u(g) * H);                  // y=0
    pts.emplace_back(u(g) * W, D + n(g), u(g) * H);              // y=D
    pts.emplace_back(u(g) * W, u(g) * D, u(g) * H);              // clutter / outliers
  }
  RansacParams rp;
  rp.min_inliers = 1000;
  auto planes = extract_planes(pts, rp);
  CHECK(planes.size() >= 6);
  int horizontal = 0, vertical = 0;
  for (size_t i = 0; i < std::min<size_t>(6, planes.size()); ++i) {
    if (std::abs(planes[i].n.z()) > 0.99) ++horizontal;
    if (std::abs(planes[i].n.z()) < 0.01) ++vertical;
    CHECK(planes[i].inliers.size() > 3000);
  }
  CHECK(horizontal == 2);
  CHECK(vertical == 4);
}

TEST_MAIN()
