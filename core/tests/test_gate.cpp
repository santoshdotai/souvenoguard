#include "measurepro/gate.hpp"
#include "measurepro/types.hpp"
#include "test_framework.hpp"

using namespace mp;

TEST(tolerance_rule) {
  AccuracySpec s;
  CHECK_NEAR(linear_tolerance(1.0, s), 0.02, 1e-12);   // 2 cm floor dominates
  CHECK_NEAR(linear_tolerance(2.0, s), 0.02, 1e-12);   // crossover
  CHECK_NEAR(linear_tolerance(10.0, s), 0.10, 1e-12);  // 1% dominates
  CHECK_NEAR(area_tolerance(100.0, s), 1.0, 1e-12);
}

TEST(confidence_values) {
  // 2.576 sigma two-sided ~ 99%.
  CHECK_NEAR(confidence_within(2.5758, 1.0), 0.99, 1e-4);
  CHECK_NEAR(confidence_within(1.0, 1.0), 0.6827, 1e-4);
  CHECK(confidence_within(1.0, 1.0, 0.5) < confidence_within(1.0, 1.0, 0.0));
  CHECK_NEAR(confidence_within(0.1, 0.0, 0.05), 1.0, 0);
  CHECK_NEAR(confidence_within(0.1, 0.0, 0.2), 0.0, 0);
}

TEST(gate_blocks_uncertain_values) {
  AccuracySpec s;
  // 5 m wall: tol 5 cm. sigma 1 cm -> 5 sigma -> final.
  CHECK(gate_linear(5.0, 0.01, 0.0, s).is_final);
  // sigma 2.5 cm -> 2 sigma -> ~95% -> not final.
  CHECK(!gate_linear(5.0, 0.025, 0.0, s).is_final);
  // Inflation makes the gate stricter.
  s.sigma_inflation = 3.0;
  CHECK(!gate_linear(5.0, 0.01, 0.0, s).is_final);
  // NaN sigma never final.
  CHECK(!gate_linear(5.0, std::nan(""), 0.0, AccuracySpec{}).is_final);
}

TEST(polygon_helpers) {
  std::vector<Vec2> sq = {Vec2(0, 0), Vec2(2, 0), Vec2(2, 3), Vec2(0, 3)};
  CHECK_NEAR(polygon_signed_area(sq), 6.0, 1e-12);
  std::vector<Vec2> cw(sq.rbegin(), sq.rend());
  CHECK_NEAR(polygon_signed_area(cw), -6.0, 1e-12);
  CHECK(point_in_polygon(Vec2(1, 1), sq));
  CHECK(!point_in_polygon(Vec2(3, 1), sq));
  CHECK_NEAR(wrap_angle(3 * kPi), kPi, 1e-12);
  CHECK_NEAR(wrap_angle(-kPi / 2 - 2 * kPi), -kPi / 2, 1e-12);
}

TEST_MAIN()
