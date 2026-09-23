#include "measurepro/export.hpp"
#include "measurepro/synthetic.hpp"
#include "test_framework.hpp"

using namespace mp;

TEST(imperial_formatting) {
  CHECK(format_length(0.3048, Units::Imperial) == "1' 0\"");
  CHECK(format_length(3.4, Units::Imperial) == "11' 1 7/8\"");
  CHECK(format_length(2.5, Units::Metric) == "2.50 m");
  CHECK(format_area(10.0, Units::Imperial).find("107.6 sq ft") == 0);
}

TEST(exports_contain_plan) {
  SynthRoomSpec spec;
  for (auto& r : standard_room_suite())
    if (r.name == "bedroom_4x3.5") spec = r;
  SensorSim s{tier_assumptions(DeviceTier::A), true};
  s.a.scale_sigma = 0;
  auto sample = synthesize_room(spec, s, 5);
  FloorPlan p = FloorPlanExtractor(extract_params_for_tier(DeviceTier::A)).extract(sample.cloud);
  CHECK(p.ok);
  const std::string j = to_json(p, "Test \"room\"");
  CHECK(j.find("\"schema\": \"measurepro.floorplan/1\"") != std::string::npos);
  CHECK(j.find("\\\"room\\\"") != std::string::npos);
  CHECK(j.find("\"camplan\"") != std::string::npos);
  CHECK(j.find("\"type\": \"door\"") != std::string::npos);
  const std::string svg = to_svg(p, Units::Metric);
  CHECK(svg.find("<svg") == 0);
  CHECK(svg.find("Area") != std::string::npos);
  const std::string dxf = to_dxf(p);
  CHECK(dxf.find("WALLS") != std::string::npos);
  CHECK(dxf.rfind("EOF\n") == dxf.size() - 4);
  FloorPlan bad;
  bad.error = "Outline not closed";
  CHECK(to_json(bad, "x").find("Outline not closed") != std::string::npos);
}

TEST_MAIN()
