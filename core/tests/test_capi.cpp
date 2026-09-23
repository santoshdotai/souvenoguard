// C API tests: ARKit depth unprojection, cloud budget and persistence, and an
// end-to-end room build / verify / export / accuracy CSV through the C layer.
#include <cstdio>
#include <string>
#include <vector>

#include "measurepro/synthetic.hpp"
#include "measurepro_c.h"
#include "test_framework.hpp"

using namespace mp;

namespace {
std::string take(char* s) {
  std::string out = s ? s : "";
  mp_string_free(s);
  return out;
}
const float kIdentity[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}  // namespace

TEST(arkit_depth_unprojection_axes) {
  // 5x5 depth map, all 2 m, principal point at the centre pixel.
  const int W = 5, H = 5;
  std::vector<float> depth(W * H, 2.0f);
  mp_cloud* c = mp_cloud_create(0.001, 10, 1000);
  const int n = mp_cloud_add_arkit_depth(c, depth.data(), W * sizeof(float), nullptr, 0, W, H, 2.0f, 2.0f,
                                         2.0f, 2.0f, kIdentity, 1, 0, 0.1f, 5.0f);
  CHECK(n == 25);
  // Save/load and read back through a synthetic lookup of the centre and top pixel.
  CHECK(mp_cloud_save(c, "/tmp/mp_capi_test.bin") == 0);
  mp_cloud* d = mp_cloud_load("/tmp/mp_capi_test.bin");
  CHECK(d && mp_cloud_size(d) == 25);
  mp_cloud_destroy(d);
  mp_cloud_destroy(c);

  // Single pixels to check the frame conversion exactly.
  float one = 2.0f;
  mp_cloud* e = mp_cloud_create(0.001, 10, 10);
  // Centre pixel (u = cx, v = cy): camera looks down ARKit -Z -> core +Y, height 0.
  CHECK(mp_cloud_add_arkit_depth(e, &one, sizeof(float), nullptr, 0, 1, 1, 1.f, 1.f, 0.f, 0.f, kIdentity, 1, 0,
                                 0.1f, 5.f) == 1);
  // Pixel above the principal point (v < cy): ARKit +Y -> core +Z (up).
  CHECK(mp_cloud_add_arkit_depth(e, &one, sizeof(float), nullptr, 0, 1, 1, 1.f, 1.f, 0.f, 1.f, kIdentity, 1, 0,
                                 0.1f, 5.f) == 1);
  mp_cloud_save(e, "/tmp/mp_capi_axes.bin");
  mp_cloud_destroy(e);
  FILE* f = std::fopen("/tmp/mp_capi_axes.bin", "rb");
  CHECK(f != nullptr);
  if (f) {
    std::fseek(f, 8 + 4 + 8 + 4, SEEK_SET);
    float p[6] = {0};
    CHECK(std::fread(p, sizeof(float), 6, f) == 6);
    std::fclose(f);
    CHECK_NEAR(p[0], 0.0, 1e-6);
    CHECK_NEAR(p[1], 2.0, 1e-6);  // forward
    CHECK_NEAR(p[2], 0.0, 1e-6);
    CHECK_NEAR(p[4], 2.0, 1e-6);
    CHECK_NEAR(p[5], 2.0, 1e-6);  // (v - cy) = -1 -> up by d/fy = 2
  }
}

TEST(confidence_and_range_filters) {
  std::vector<float> depth = {1.0f, 1.0f, 9.0f, 0.05f};
  std::vector<uint8_t> conf = {2, 1, 2, 2};
  mp_cloud* c = mp_cloud_create(0.001, 10, 100);
  const int n = mp_cloud_add_arkit_depth(c, depth.data(), 4 * sizeof(float), conf.data(), 4, 4, 1, 1.f, 1.f,
                                         0.f, 0.f, kIdentity, 1, 2, 0.3f, 5.f);
  CHECK(n == 1);  // low confidence, too far, too near all rejected
  mp_cloud_destroy(c);
}

TEST(voxel_budget) {
  mp_cloud* c = mp_cloud_create(0.05, 4, 1000);
  std::vector<float> pts;
  for (int i = 0; i < 10; ++i) {
    pts.push_back(0.01f);
    pts.push_back(0.01f);
    pts.push_back(0.01f);
  }
  CHECK(mp_cloud_add_points(c, pts.data(), 10) == 4);
  mp_cloud* k = mp_cloud_clone(c);
  CHECK(mp_cloud_size(k) == 4);
  mp_cloud_destroy(k);
  mp_cloud_destroy(c);
}

TEST(room_end_to_end_through_c) {
  SynthRoomSpec spec;
  for (auto& r : standard_room_suite())
    if (r.name == "bedroom_4x3.5") spec = r;
  SensorSim s{tier_assumptions(DeviceTier::A), false};
  s.a.scale_sigma = 0.0;
  const auto sample = synthesize_room(spec, s, 3);
  std::vector<float> xyz;
  for (const auto& p : sample.cloud.points) {
    xyz.push_back(static_cast<float>(p.x()));
    xyz.push_back(static_cast<float>(p.y()));
    xyz.push_back(static_cast<float>(p.z()));
  }
  mp_cloud* c = mp_cloud_create(0.05, 50, 1000000);
  CHECK(mp_cloud_add_points(c, xyz.data(), static_cast<int>(sample.cloud.points.size())) > 10000);
  mp_room_options o{0, 0.999, 1.0};
  mp_room* r = mp_room_create(&o);
  const std::string plan = take(mp_room_build(r, c));
  CHECK(plan.find("\"ok\": true") != std::string::npos);
  CHECK(plan.find("\"walls\"") != std::string::npos);
  const std::string ver = take(mp_room_verify(r, 0, 4.0, 0.0015));
  CHECK(ver.find("\"ok\": true") != std::string::npos);
  CHECK(take(mp_room_export(r, 1, 1, "t")).find("<svg") == 0);
  CHECK(take(mp_room_export(r, 2, 0, "t")).find("WALLS") != std::string::npos);
  const double truth[4] = {4.0, 3.5, 4.0, 3.5};
  const std::string csv = take(mp_room_accuracy_csv(r, "bedroom", truth, 4, 14.0, 2.7));
  CHECK(csv.find("space,tier") == 0);
  CHECK(csv.find("area") != std::string::npos);
  mp_room_destroy(r);
  mp_cloud_destroy(c);
}

TEST(empty_cloud_fails_cleanly) {
  mp_cloud* c = mp_cloud_create(0.05, 4, 100);
  mp_room* r = mp_room_create(nullptr);
  const std::string plan = take(mp_room_build(r, c));
  CHECK(plan.find("\"ok\": false") != std::string::npos);
  CHECK(plan.find("\"error\"") != std::string::npos);
  CHECK(take(mp_room_verify(r, 0, 4.0, 0.001)).find("\"ok\": false") != std::string::npos);
  mp_room_destroy(r);
  mp_cloud_destroy(c);
}

TEST_MAIN()
