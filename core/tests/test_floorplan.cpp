#include <algorithm>

#include "measurepro/floorplan.hpp"
#include "measurepro/synthetic.hpp"
#include "measurepro/validation.hpp"
#include "test_framework.hpp"

using namespace mp;

namespace {

SynthRoomSpec find_room(const std::string& name) {
  for (auto& r : standard_room_suite())
    if (r.name == name) return r;
  return {};
}

SensorSim sensor(DeviceTier t, bool scale_error = false) {
  SensorSim s{tier_assumptions(t), true};
  if (!scale_error) s.a.scale_sigma = 0.0;
  return s;
}

struct Run {
  FloorPlan plan;
  PlanModel model;
  GroundTruth gt;
  bool matched = false;
  SynthRoomSample sample;
};

Run run(const SynthRoomSpec& spec, DeviceTier t, uint64_t seed, bool scale_error = false) {
  Run r;
  r.sample = synthesize_room(spec, sensor(t, scale_error), seed);
  FloorPlanExtractor ex(extract_params_for_tier(t));
  r.plan = ex.extract(r.sample.cloud, &r.model);
  if (r.plan.ok) r.matched = ground_truth_from_polygon(r.plan, r.sample.gt_polygon, spec.ceiling, &r.gt);
  return r;
}

}  // namespace

TEST(rectangle_room_tier_a) {
  auto r = run(find_room("bedroom_4x3.5"), DeviceTier::A, 11);
  CHECK(r.plan.ok);
  CHECK(r.matched);
  CHECK(r.plan.walls.size() == 4);
  if (!r.matched) return;
  for (size_t k = 0; k < r.plan.walls.size(); ++k) {
    CHECK_NEAR(r.plan.walls[k].length, r.gt.wall_lengths[k], 0.02);
    // Reported sigma is in the right ballpark (not absurdly small or large).
    CHECK(r.plan.walls[k].sigma > 0.001 && r.plan.walls[k].sigma < 0.02);
  }
  CHECK_NEAR(r.plan.area, r.gt.area, 0.01 * r.gt.area);
  CHECK(r.plan.has_ceiling);
  CHECK_NEAR(r.plan.ceiling_height, 2.7, 0.02);
}

TEST(l_shape_topology) {
  auto r = run(find_room("L_10x8"), DeviceTier::A, 12);
  CHECK(r.plan.ok);
  CHECK(r.matched);
  CHECK(r.plan.walls.size() == 6);
  if (r.matched) CHECK_NEAR(r.plan.area, r.gt.area, 0.01 * r.gt.area);
}

TEST(u_and_t_shapes) {
  for (const char* name : {"U_8x6", "T_9x7"}) {
    auto r = run(find_room(name), DeviceTier::A, 13);
    CHECK(r.plan.ok);
    CHECK(r.matched);
  }
}

TEST(manhattan_prior_does_not_force_tilted_wall) {
  auto r = run(find_room("near_manhattan_1.5deg"), DeviceTier::A, 14);
  CHECK(r.plan.ok);
  CHECK(r.matched);
  if (!r.matched) return;
  // The 1.5 deg wall must not be snapped; its neighbours' lengths stay accurate.
  int snapped = 0;
  for (const auto& w : r.plan.walls) snapped += w.snapped;
  CHECK(snapped < 4);
  for (size_t k = 0; k < r.plan.walls.size(); ++k)
    CHECK_NEAR(r.plan.walls[k].length, r.gt.wall_lengths[k], 0.03);
}

TEST(non_manhattan_trapezoid) {
  auto r = run(find_room("trapezoid_7x5"), DeviceTier::A, 15);
  CHECK(r.plan.ok);
  CHECK(r.matched);
  if (r.matched) CHECK_NEAR(r.plan.area, r.gt.area, 0.01 * r.gt.area);
}

TEST(door_and_window_detected) {
  auto r = run(find_room("bedroom_4x3.5"), DeviceTier::A, 16);
  CHECK(r.plan.ok);
  int doors = 0, windows = 0;
  for (const auto& w : r.plan.walls) {
    for (const auto& o : w.openings) {
      if (o.type == Opening::Type::Door) {
        ++doors;
        CHECK_NEAR(o.width(), 0.9, 0.15);
      }
      if (o.type == Opening::Type::Window) {
        ++windows;
        CHECK_NEAR(o.width(), 1.5, 0.15);
      }
    }
  }
  CHECK(doors == 1);
  CHECK(windows == 1);
}

TEST(furniture_rejected_as_walls) {
  auto spec = find_room("office_cluttered_7x5");
  auto s = synthesize_room(spec, sensor(DeviceTier::A), 17);
  // Without segmentation labels, the height filter must still reject furniture.
  s.cloud.labels.clear();
  FloorPlanExtractor ex(extract_params_for_tier(DeviceTier::A));
  FloorPlan p = ex.extract(s.cloud);
  CHECK(p.ok);
  CHECK(p.walls.size() == 4);
}

TEST(column_becomes_obstacle) {
  auto r = run(find_room("column_10x8"), DeviceTier::A, 18);
  CHECK(r.plan.ok);
  CHECK(r.plan.walls.size() == 4);
  CHECK(r.plan.obstacles.size() == 1);
}

TEST(tier_c_needs_verification) {
  // 1% scale error: without a reference the gate must not mark walls final.
  auto spec = find_room("living_6x4.5");
  SensorSim s = sensor(DeviceTier::C, true);
  s.a.scale_sigma = 0.01;
  auto sample = synthesize_room(spec, s, 99);
  // Force a clearly visible scale error.
  for (auto& p : sample.cloud.points) p *= (1.0 + 0.012) / (1.0 + sample.true_scale_error);
  FloorPlanExtractor ex(extract_params_for_tier(DeviceTier::C));
  PlanModel m;
  FloorPlan before = ex.extract(sample.cloud, &m);
  CHECK(before.ok);
  if (!before.ok) return;
  GroundTruth gt;
  CHECK(ground_truth_from_polygon(before, sample.gt_polygon, spec.ceiling, &gt));
  const int longest = static_cast<int>(
      std::max_element(gt.wall_lengths.begin(), gt.wall_lengths.end()) - gt.wall_lengths.begin());
  int final_before = 0;
  for (const auto& w : before.walls) final_before += w.gate.is_final;
  CHECK(!before.area_gate.is_final);  // 2.4% area error must not pass
  // Laser on the longest wall (+/- 1.5 mm).
  FloorPlan after = ex.apply_verification(&m, longest, gt.wall_lengths[longest] + 0.001, 0.0015);
  CHECK(after.ok);
  CHECK_NEAR(after.scale, 1.0 / 1.012, 0.004);
  CHECK_NEAR(after.area, gt.area, 0.01 * gt.area);
  int final_after = 0;
  for (size_t k = 0; k < after.walls.size(); ++k) {
    final_after += after.walls[k].gate.is_final;
    if (after.walls[k].gate.is_final) {
      CHECK(std::abs(after.walls[k].length - gt.wall_lengths[k]) <= linear_tolerance(gt.wall_lengths[k], {}));
    }
  }
  CHECK(final_after >= final_before);
}

TEST(inconsistent_verification_flagged) {
  auto spec = find_room("square_5x5");
  auto sample = synthesize_room(spec, sensor(DeviceTier::A), 21);
  FloorPlanExtractor ex(extract_params_for_tier(DeviceTier::A));
  PlanModel m;
  FloorPlan p = ex.extract(sample.cloud, &m);
  CHECK(p.ok);
  if (!p.ok) return;
  // User measured the wrong wall / typo: 5% off.
  FloorPlan q = ex.apply_verification(&m, 0, p.walls[0].length * 1.05, 0.0015);
  CHECK(!q.all_final);
  for (const auto& w : q.walls) CHECK(!w.gate.is_final);
  // Correcting the typo must be accepted (compared with the scan, not the typo).
  GroundTruth gt;
  CHECK(ground_truth_from_polygon(p, sample.gt_polygon, spec.ceiling, &gt));
  FloorPlan fixed = ex.apply_verification(&m, 0, gt.wall_lengths[0], 0.0015);
  int final_walls = 0;
  for (const auto& w : fixed.walls) final_walls += w.gate.is_final;
  CHECK(final_walls > 0);
  for (const auto& w : fixed.warnings) CHECK(w.rfind("Verification differs", 0) != 0);
}

TEST(missing_wall_is_not_final) {
  auto spec = find_room("L_6x6");
  auto sample = synthesize_room(spec, sensor(DeviceTier::A), 22);
  // Remove wall points of edge 3 ((3,3)->(3,6)) as if never scanned.
  const Vec2 A = sample.gt_polygon[3], B = sample.gt_polygon[4];
  PointCloud c;
  for (size_t i = 0; i < sample.cloud.points.size(); ++i) {
    const Vec2 p = sample.cloud.points[i].head<2>();
    const Vec2 d = (B - A).normalized();
    const double u = (p - A).dot(d), off = std::abs((p - A).dot(Vec2(-d.y(), d.x())));
    if (off < 0.1 && u > -0.2 && u < (B - A).norm() + 0.2) continue;
    c.points.push_back(sample.cloud.points[i]);
    c.labels.push_back(sample.cloud.labels[i]);
  }
  FloorPlanExtractor ex(extract_params_for_tier(DeviceTier::A));
  FloorPlan p = ex.extract(c);
  // Either the outline fails to close, or whatever closes is not final.
  if (p.ok) {
    CHECK(!p.all_final);
    CHECK(!p.area_gate.is_final);
  } else {
    CHECK(!p.error.empty());
  }
}

TEST_MAIN()
