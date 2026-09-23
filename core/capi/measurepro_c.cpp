#include "measurepro_c.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>

#include "measurepro/export.hpp"
#include "measurepro/floorplan.hpp"
#include "measurepro/tiers.hpp"
#include "measurepro/validation.hpp"

struct mp_cloud {
  mp::PointCloud cloud;
  double voxel = 0.05;
  int max_per_voxel = 4;
  int max_points = 600000;
  std::unordered_map<uint64_t, uint8_t> voxels;
};

struct mp_room {
  mp::DeviceTier tier = mp::DeviceTier::A;
  mp::ExtractParams params;
  mp::PlanModel model;
  mp::FloorPlan plan;
  bool built = false;
};

namespace {

char* dup(const std::string& s) {
  char* p = static_cast<char*>(std::malloc(s.size() + 1));
  if (p) std::memcpy(p, s.c_str(), s.size() + 1);
  return p;
}

std::string error_json(const std::string& msg) {
  mp::FloorPlan fp;
  fp.error = msg;
  return mp::to_json(fp, "");
}

uint64_t voxel_key(const mp::Vec3& p, double v) {
  // 21 bits per axis (+/- ~52 km at 5 cm): plenty for one building.
  auto q = [v](double x) { return static_cast<uint64_t>(static_cast<int64_t>(std::floor(x / v)) + (1 << 20)) & 0x1FFFFF; };
  return (q(p.x()) << 42) | (q(p.y()) << 21) | q(p.z());
}

bool accept(mp_cloud* c, const mp::Vec3& p) {
  if (static_cast<int>(c->cloud.points.size()) >= c->max_points) return false;
  if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) return false;
  uint8_t& n = c->voxels[voxel_key(p, c->voxel)];
  if (n >= c->max_per_voxel) return false;
  ++n;
  c->cloud.points.push_back(p);
  return true;
}

const char kMagic[8] = {'M', 'P', 'C', 'L', 'O', 'U', 'D', '1'};

}  // namespace

extern "C" {

const char* mp_version(void) { return "0.2.0"; }

void mp_string_free(char* s) { std::free(s); }

mp_cloud* mp_cloud_create(double voxel_m, int max_per_voxel, int max_points) {
  try {
    auto* c = new mp_cloud;
    if (voxel_m > 0) c->voxel = voxel_m;
    if (max_per_voxel > 0) c->max_per_voxel = std::min(max_per_voxel, 255);
    if (max_points > 0) c->max_points = max_points;
    return c;
  } catch (...) {
    return nullptr;
  }
}

void mp_cloud_destroy(mp_cloud* c) { delete c; }

mp_cloud* mp_cloud_clone(const mp_cloud* c) {
  if (!c) return nullptr;
  try {
    return new mp_cloud(*c);
  } catch (...) {
    return nullptr;
  }
}

int mp_cloud_size(const mp_cloud* c) { return c ? static_cast<int>(c->cloud.points.size()) : 0; }

int mp_cloud_add_points(mp_cloud* c, const float* xyz, int n) {
  if (!c || !xyz || n <= 0) return 0;
  try {
    int added = 0;
    for (int i = 0; i < n; ++i) added += accept(c, mp::Vec3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
    return added;
  } catch (...) {
    return 0;
  }
}

int mp_cloud_add_arkit_depth(mp_cloud* c, const void* depth, size_t depth_row_bytes,
                             const uint8_t* confidence, size_t conf_row_bytes, int width, int height,
                             float fx, float fy, float cx, float cy, const float* m, int stride,
                             int min_confidence, float min_depth, float max_depth) {
  if (!c || !depth || !m || width <= 0 || height <= 0 || fx <= 0 || fy <= 0) return 0;
  if (stride < 1) stride = 1;
  try {
    const auto* base = static_cast<const uint8_t*>(depth);
    int added = 0;
    for (int v = 0; v < height; v += stride) {
      const float* row = reinterpret_cast<const float*>(base + static_cast<size_t>(v) * depth_row_bytes);
      const uint8_t* crow = confidence ? confidence + static_cast<size_t>(v) * conf_row_bytes : nullptr;
      for (int u = 0; u < width; u += stride) {
        const float d = row[u];
        if (!(d >= min_depth && d <= max_depth)) continue;
        if (crow && crow[u] < min_confidence) continue;
        // ARKit camera frame: x right, y up, looking down -z; image v grows downward.
        const float xc = (u - cx) / fx * d;
        const float yc = -(v - cy) / fy * d;
        const float zc = -d;
        // Column-major 4x4: world = M * [xc, yc, zc, 1].
        const double X = m[0] * xc + m[4] * yc + m[8] * zc + m[12];
        const double Y = m[1] * xc + m[5] * yc + m[9] * zc + m[13];
        const double Z = m[2] * xc + m[6] * yc + m[10] * zc + m[14];
        added += accept(c, mp::Vec3(X, -Z, Y));
      }
    }
    return added;
  } catch (...) {
    return 0;
  }
}

int mp_cloud_save(const mp_cloud* c, const char* path) {
  if (!c || !path) return -1;
  std::ofstream f(path, std::ios::binary);
  if (!f) return -1;
  const uint32_t n = static_cast<uint32_t>(c->cloud.points.size());
  const float hdr[2] = {static_cast<float>(c->voxel), static_cast<float>(c->max_per_voxel)};
  const int32_t maxp = c->max_points;
  f.write(kMagic, sizeof(kMagic));
  f.write(reinterpret_cast<const char*>(&n), sizeof(n));
  f.write(reinterpret_cast<const char*>(hdr), sizeof(hdr));
  f.write(reinterpret_cast<const char*>(&maxp), sizeof(maxp));
  for (const auto& p : c->cloud.points) {
    const float xyz[3] = {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
    f.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
  }
  return f ? 0 : -1;
}

mp_cloud* mp_cloud_load(const char* path) {
  if (!path) return nullptr;
  try {
    std::ifstream f(path, std::ios::binary);
    char magic[8];
    uint32_t n = 0;
    float hdr[2];
    int32_t maxp = 0;
    if (!f.read(magic, 8) || std::memcmp(magic, kMagic, 8) != 0) return nullptr;
    if (!f.read(reinterpret_cast<char*>(&n), sizeof(n))) return nullptr;
    if (!f.read(reinterpret_cast<char*>(hdr), sizeof(hdr))) return nullptr;
    if (!f.read(reinterpret_cast<char*>(&maxp), sizeof(maxp))) return nullptr;
    mp_cloud* c = mp_cloud_create(hdr[0], static_cast<int>(hdr[1]), std::max<int32_t>(maxp, n));
    if (!c) return nullptr;
    std::vector<float> buf(3 * static_cast<size_t>(n));
    if (n && !f.read(reinterpret_cast<char*>(buf.data()), buf.size() * sizeof(float))) {
      delete c;
      return nullptr;
    }
    // Loading re-applies the voxel budget, which keeps every saved point.
    for (uint32_t i = 0; i < n; ++i) {
      const mp::Vec3 p(buf[3 * i], buf[3 * i + 1], buf[3 * i + 2]);
      uint8_t& vn = c->voxels[voxel_key(p, c->voxel)];
      if (vn < 255) ++vn;
      c->cloud.points.push_back(p);
    }
    return c;
  } catch (...) {
    return nullptr;
  }
}

mp_room* mp_room_create(const mp_room_options* opts) {
  try {
    auto* r = new mp_room;
    mp::DeviceTier tier = mp::DeviceTier::A;
    if (opts && opts->tier == 1) tier = mp::DeviceTier::B;
    if (opts && opts->tier == 2) tier = mp::DeviceTier::C;
    r->tier = tier;
    r->params = mp::extract_params_for_tier(tier);
    if (opts && opts->required_confidence > 0 && opts->required_confidence < 1)
      r->params.spec.required_confidence = opts->required_confidence;
    if (opts && opts->sigma_inflation > 0) r->params.spec.sigma_inflation = opts->sigma_inflation;
    return r;
  } catch (...) {
    return nullptr;
  }
}

void mp_room_destroy(mp_room* r) { delete r; }

char* mp_room_build(mp_room* r, const mp_cloud* cloud) {
  if (!r || !cloud) return dup(error_json("internal: null handle"));
  try {
    const mp::FloorPlanExtractor ex(r->params);
    r->plan = ex.extract(cloud->cloud, &r->model);
    r->built = r->plan.ok;
    return dup(mp::to_json(r->plan, ""));
  } catch (const std::exception& e) {
    r->built = false;
    return dup(error_json(std::string("internal: ") + e.what()));
  } catch (...) {
    r->built = false;
    return dup(error_json("internal error"));
  }
}

char* mp_room_verify(mp_room* r, int wall_id, double measured_m, double sigma_m) {
  if (!r || !r->built) return dup(error_json("Build the plan before verifying."));
  try {
    const mp::FloorPlanExtractor ex(r->params);
    r->plan = ex.apply_verification(&r->model, wall_id, measured_m, sigma_m);
    return dup(mp::to_json(r->plan, ""));
  } catch (...) {
    return dup(error_json("internal error"));
  }
}

char* mp_room_export(const mp_room* r, int format, int imperial, const char* project_name) {
  if (!r) return nullptr;
  try {
    const std::string name = project_name ? project_name : "";
    switch (format) {
      case 0: return dup(mp::to_json(r->plan, name));
      case 1: return dup(mp::to_svg(r->plan, imperial ? mp::Units::Imperial : mp::Units::Metric));
      case 2: return dup(mp::to_dxf(r->plan));
      default: return nullptr;
    }
  } catch (...) {
    return nullptr;
  }
}

char* mp_room_accuracy_csv(const mp_room* r, const char* space_name, const double* wall_truth_m,
                           int n_walls, double area_truth_m2, double ceiling_truth_m) {
  if (!r) return nullptr;
  try {
    mp::GroundTruth gt;
    gt.name = space_name ? space_name : "space";
    for (int i = 0; i < n_walls && wall_truth_m; ++i) gt.wall_lengths.push_back(wall_truth_m[i]);
    gt.area = area_truth_m2 > 0 ? area_truth_m2 : 0;
    gt.ceiling = ceiling_truth_m > 0 ? ceiling_truth_m : 0;
    mp::SpaceReport rep = mp::evaluate_plan(r->plan, gt, r->params.spec);
    rep.tier = mp::tier_name(r->tier);
    rep.mode = "device";
    if (rep.topology_ok) {
      std::vector<mp::ItemError> kept;
      for (size_t k = 0; k < rep.walls.size(); ++k)
        if (gt.wall_lengths[k] > 0) kept.push_back(rep.walls[k]);
      rep.walls.swap(kept);
    }
    std::ostringstream os;
    mp::write_csv({rep}, os);
    return dup(os.str());
  } catch (...) {
    return nullptr;
  }
}

}  // extern "C"
