#include "measurepro/synthetic.hpp"
#include "measurepro/zones.hpp"
#include "test_framework.hpp"

using namespace mp;

TEST(small_floor_single_zone) {
  auto plan = plan_zones(rectangle_outline(4000 / kSqftPerM2, 1.5));
  CHECK(plan.single_zone);
  CHECK(plan.zones.size() == 1);
  CHECK(plan.anchors.size() == 2);
}

TEST(lakh_sqft_zoning) {
  const double area = 100000 / kSqftPerM2;
  auto outline = rectangle_outline(area, 1.6);
  ZonePlanParams p;
  auto plan = plan_zones(outline, p);
  CHECK(!plan.single_zone);
  CHECK_NEAR(plan.floor_area_m2, area, 1e-6);
  double covered = 0;
  for (const auto& z : plan.zones) {
    covered += z.core_area();
    CHECK(z.core_area() <= p.max_zone_m2 + 1e-9);
    CHECK(z.core_area() >= 0.5 * p.target_zone_m2);
    // Scan area includes overlap.
    CHECK((z.scan_max - z.scan_min).prod() > z.core_area());
    // Every zone shares >= 2 anchors (markers) for merging.
    CHECK(z.anchors.size() >= 2);
  }
  CHECK_NEAR(covered, area, 1e-6);
  for (const auto& a : plan.anchors) CHECK(point_in_polygon(a.pos, outline));
}

TEST(l_shaped_floor_drops_empty_cells) {
  const double s = 60;
  std::vector<Vec2> L = {Vec2(0, 0), Vec2(2 * s, 0), Vec2(2 * s, s), Vec2(s, s), Vec2(s, 2 * s), Vec2(0, 2 * s)};
  auto plan = plan_zones(L);
  double covered = 0;
  for (const auto& z : plan.zones) covered += z.core_area();
  CHECK(covered < 0.9 * (2 * s) * (2 * s));  // empty quadrant cells dropped
  CHECK(covered >= polygon_area(L) - 1e-6);
}

TEST_MAIN()
