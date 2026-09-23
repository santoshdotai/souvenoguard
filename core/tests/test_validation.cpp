#include <sstream>

#include "measurepro/validation.hpp"
#include "test_framework.hpp"

using namespace mp;

namespace {
FloorPlan fake_plan(const std::vector<double>& lengths, double sigma) {
  FloorPlan p;
  p.ok = true;
  for (size_t k = 0; k < lengths.size(); ++k) {
    WallResult w;
    w.id = static_cast<int>(k);
    w.length = lengths[k];
    w.sigma = sigma;
    w.gate = gate_linear(w.length, sigma, 0, AccuracySpec{});
    p.walls.push_back(w);
  }
  p.area = lengths[0] * lengths[1];
  p.area_sigma = sigma * 5;
  p.area_gate = gate_area(p.area, p.area_sigma, 0, AccuracySpec{});
  return p;
}
}  // namespace

TEST(accuracy_test_mode_detects_false_final) {
  // App says 5.00 m final (sigma 5 mm) but truth is 5.10 m -> 2% error -> false final.
  FloorPlan p = fake_plan({5.00, 4.00, 5.00, 4.00}, 0.005);
  GroundTruth gt{"room", {5.10, 4.00, 5.00, 4.00}, 20.0, 0};
  SpaceReport r = evaluate_plan(p, gt, AccuracySpec{});
  CHECK(r.walls.size() == 4);
  CHECK(!r.walls[0].within);
  CHECK(r.walls[0].false_final());
  CHECK(r.walls[1].within);
  ValidationSummary s = summarize({r});
  CHECK(s.walls_false_final == 1);
  CHECK(!s.gate_pass());
  std::ostringstream csv;
  write_csv({r}, csv);
  CHECK(csv.str().find("wall 0") != std::string::npos);
}

TEST(match_polygon_cyclic) {
  std::vector<Vec2> t = {Vec2(0, 0), Vec2(4, 0), Vec2(4, 3), Vec2(0, 3)};
  std::vector<Vec2> m = {Vec2(4, 3.01), Vec2(0, 3), Vec2(0, 0), Vec2(4.01, 0)};
  CHECK(match_polygon(m, t) == 2);
  m.pop_back();
  CHECK(match_polygon(m, t) == -1);
}

TEST(topology_mismatch_counts_against_gate) {
  FloorPlan p = fake_plan({5.00, 4.00, 5.00}, 0.001);
  GroundTruth gt{"room", {5, 4, 5, 4}, 20.0, 0};
  SpaceReport r = evaluate_plan(p, gt, AccuracySpec{});
  CHECK(!r.topology_ok);
  ValidationSummary s = summarize({r});
  CHECK(s.walls_false_final == 3);
}

TEST_MAIN()
