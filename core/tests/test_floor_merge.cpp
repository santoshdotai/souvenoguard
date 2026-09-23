#include <sstream>

#include "measurepro/floor_merge.hpp"
#include "measurepro/synthetic.hpp"
#include "measurepro/validation.hpp"
#include "test_framework.hpp"

using namespace mp;

TEST(bundle_roundtrip) {
  FloorSimParams p;
  p.outline = rectangle_outline(12000 / kSqftPerM2, 1.4);
  auto sim = simulate_floor(p);
  CHECK(!sim.bundles.empty());
  std::stringstream ss;
  write_bundle(sim.bundles[0], ss);
  ZoneBundle b;
  std::string err;
  CHECK(read_bundle(ss, &b, &err));
  CHECK(b.num_keyframes == sim.bundles[0].num_keyframes);
  CHECK(b.markers.size() == sim.bundles[0].markers.size());
  CHECK(b.corners.size() == sim.bundles[0].corners.size());
  CHECK_NEAR(b.odometry[3].delta.x, sim.bundles[0].odometry[3].delta.x, 1e-15);
  std::stringstream bad("MPBUNDLE 1\nkeyframes 2\nodom 1 2\nend\n");
  CHECK(!read_bundle(bad, &b, &err));
}

TEST(merge_10k_sqft_floor) {
  FloorSimParams p;
  p.outline = rectangle_outline(10000 / kSqftPerM2, 1.5);
  p.seed = 4;
  auto sim = simulate_floor(p);
  FloorMerger m;
  for (auto& b : sim.bundles) m.add_bundle(b);
  for (auto& r : sim.ranges) m.add_range(r);
  MergeResult res = m.solve(sim.outline_ids);
  CHECK(res.ok);
  CHECK(res.solve.converged);
  auto rep = evaluate_merge("10k", res, sim.gt_corners, sim.outline_ids, AccuracySpec{});
  for (const auto& w : rep.walls) {
    CHECK(w.within);
    CHECK(!w.false_final());
  }
  CHECK(rep.areas[0].within);
  // Anchor-to-anchor distances recovered to a few cm. (Absolute coordinates in
  // the origin marker's frame carry that marker's ~1 deg yaw uncertainty.)
  for (const auto& [i, Mi] : sim.gt_markers) {
    for (const auto& [j, Mj] : sim.gt_markers) {
      if (j <= i) continue;
      const double est = (res.markers.at(i).t() - res.markers.at(j).t()).norm();
      const double sig = res.marker_distance_sigma(i, j);
      CHECK(sig > 0 && sig < 0.2);
      CHECK_NEAR(est, (Mi.t() - Mj.t()).norm(), 4.5 * sig);
    }
  }
  CHECK(res.consistent);
  // Estimated VIO drift parameters are sane.
  for (const auto& d : res.drift) CHECK(std::abs(d.est_scale_error) < 0.03);
}

TEST(disconnected_zone_reported) {
  FloorSimParams p;
  p.outline = rectangle_outline(20000 / kSqftPerM2, 1.5);
  auto sim = simulate_floor(p);
  // Drop every marker observation from the last zone: it can't be tied in.
  sim.bundles.back().markers.clear();
  FloorMerger m;
  for (auto& b : sim.bundles) m.add_bundle(b);
  MergeResult res = m.solve(sim.outline_ids);
  CHECK(!res.ok);
  CHECK(res.error.find("not connected") != std::string::npos);
}

namespace {
struct Moved {
  FloorSimResult sim;
  MergeResult res;
};
Moved merge_with_moved_marker(double shift) {
  FloorSimParams p;
  p.outline = rectangle_outline(20000 / kSqftPerM2, 1.5);
  p.seed = 9;
  Moved m;
  m.sim = simulate_floor(p);
  // Someone moved centre marker 4 between two zone scans: one session sees it displaced.
  for (auto& b : m.sim.bundles) {
    bool done = false;
    for (auto& mo : b.markers) {
      if (mo.marker_id == 4) {
        mo.rel.x += shift;
        done = true;
        break;
      }
    }
    if (done) break;
  }
  FloorMerger fm;
  for (auto& b : m.sim.bundles) fm.add_bundle(b);
  m.res = fm.solve(m.sim.outline_ids);
  return m;
}
}  // namespace

TEST(grossly_moved_marker_detected) {
  Moved m = merge_with_moved_marker(1.5);
  CHECK(m.res.ok);
  CHECK(!m.res.consistent);
  CHECK(!m.res.all_final);
}

TEST(subtly_moved_marker_never_false_final) {
  // 40 cm on one observation is within what a 25 m odometry leg can bend, so
  // detection is not guaranteed; the gate must still not pass wrong values.
  for (double shift : {0.1, 0.2, 0.4, 0.8}) {
    Moved m = merge_with_moved_marker(shift);
    CHECK(m.res.ok);
    auto rep = evaluate_merge("moved", m.res, m.sim.gt_corners, m.sim.outline_ids, AccuracySpec{});
    for (const auto& w : rep.walls) CHECK(!w.false_final());
    for (const auto& a : rep.areas) CHECK(!a.false_final());
  }
}

TEST_MAIN()
